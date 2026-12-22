#include "app.h"
#include "app_config.h"
#include "adc.h"
#include "can.h"
#include "i2c.h"
#include "iwdg.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979f
#define DEG2RAD (PI_F / 180.0f)

static inline float clampf(float v, float lo, float hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}

static float wrap_pi(float a)
{
  while (a > PI_F) a -= 2.0f * PI_F;
  while (a < -PI_F) a += 2.0f * PI_F;
  return a;
}

/* ---------------- state ---------------- */

typedef struct {
  TIM_HandleTypeDef *pwm;
  uint32_t ch1;
  uint32_t ch2;
  TIM_HandleTypeDef *enc;
  float sign;
  uint16_t enc_last;
  int32_t enc_acc;
  float v_meas;
  float integ;
  float duty;
  uint8_t sat_cnt;
} wheel_t;

static wheel_t s_w[4];

static volatile struct {
  float vx, vy, wz;
  uint8_t mode;      /* 0 direct wz, 1 yaw hold */
  uint8_t enabled;
  uint8_t estop;
  float yaw_target;
  uint32_t last_rx_ms;
  uint32_t faults;
} s_ch;

/* ISR / task shared feedback */
static volatile struct {
  float vx_cmd, vy_cmd, wz_cmd;
  float vx_meas, vy_meas, wz_meas;
  float w[4];
  uint8_t duty[4];
  float yaw;
  uint16_t faults;
} s_fb;

static volatile uint16_t s_adc_raw[4];
static volatile uint8_t s_adc_idx[4]; /* raw index per wheel */

static volatile float s_yaw_rad;
static volatile float s_gyro_z;
static volatile uint8_t s_imu_ok;
static float s_gyro_bias;

static volatile uint32_t s_enc_sign_ok;

/* ramp state (ISR only) */
static float s_vx_ref, s_vy_ref, s_wz_ref;
static float s_ax, s_ay, s_aw;
static float s_yaw_integ;
static float s_yaw_wz;
static uint32_t s_tick;
static uint8_t s_heading_div;
static float s_cnt_to_mps; /* 2*pi*R / CPR */
static uint16_t s_oc_cnt[4];

/* ---------------- comm buffers ---------------- */

#define RX_DMA_SIZE 64
#define RX_RING_SIZE 256
static uint8_t s_rx_dma[RX_DMA_SIZE];
static volatile uint8_t s_rx_ring[RX_RING_SIZE];
static volatile uint16_t s_rx_head, s_rx_tail;
static uint8_t s_tx_buf[64];
static uint8_t s_seq = 1;

#define CAN_Q_SIZE 16
typedef struct {
  uint32_t id;
  uint8_t dlc;
  uint8_t data[8];
} can_msg_t;
static can_msg_t s_can_q[CAN_Q_SIZE];
static volatile uint8_t s_can_head, s_can_tail;

/* ---------------- utils ---------------- */

static uint16_t crc16(const uint8_t *d, uint16_t n)
{
  uint16_t crc = 0xFFFF;
  while (n--)
  {
    crc ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

static uint16_t frame_build(uint8_t *out, uint8_t seq, uint8_t cmd, const uint8_t *pl, uint8_t len)
{
  uint16_t i = 0;
  out[i++] = 0xAA;
  out[i++] = 0x55;
  out[i++] = len;
  out[i++] = seq;
  out[i++] = cmd;
  if (len)
  {
    memcpy(&out[i], pl, len);
    i += len;
  }
  uint16_t c = crc16(&out[2], (uint16_t)(len + 3U));
  out[i++] = (uint8_t)(c & 0xFF);
  out[i++] = (uint8_t)(c >> 8);
  return i;
}

static void put_i16(uint8_t *p, int16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((uint16_t)v >> 8); }
static int16_t get_i16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

/* ---------------- motor/encoder ---------------- */

static void pwm_apply(wheel_t *w, float duty)
{
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(w->pwm);
  uint32_t c = (uint32_t)(clampf(fabsf(duty), 0.0f, 1.0f) * (float)arr);
  if (duty >= 0.0f)
  {
    __HAL_TIM_SET_COMPARE(w->pwm, w->ch1, c);
    __HAL_TIM_SET_COMPARE(w->pwm, w->ch2, 0);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(w->pwm, w->ch1, 0);
    __HAL_TIM_SET_COMPARE(w->pwm, w->ch2, c);
  }
}

static void motors_off(void)
{
  for (int i = 0; i < 4; i++)
  {
    s_w[i].integ = 0.0f;
    s_w[i].duty = 0.0f;
    pwm_apply(&s_w[i], 0.0f);
  }
  s_vx_ref = s_vy_ref = s_wz_ref = 0.0f;
  s_ax = s_ay = s_aw = 0.0f;
}

static float slew_axis(float val, float target, float *acc, float acc_max, float jerk_max)
{
  float err = target - val;
  float a_des = clampf(err / CTRL_DT, -acc_max, acc_max);
  float a = *acc + clampf(a_des - *acc, -jerk_max * CTRL_DT, jerk_max * CTRL_DT);
  float nv = val + a * CTRL_DT;
  if ((err > 0.0f && nv > target) || (err < 0.0f && nv < target))
  {
    nv = target;
    a = 0.0f;
  }
  *acc = a;
  return nv;
}

/* ---------------- heading / wheels (TIM6 ISR) ---------------- */

static void heading_step(void)
{
  if (!s_imu_ok) return;
  if (s_ch.mode != 1U) return;

  float err = wrap_pi(s_ch.yaw_target - s_yaw_rad);
  float corr = YAW_KP * err + s_yaw_integ;
  corr = clampf(corr, -YAW_CORR_MAX_RPS, YAW_CORR_MAX_RPS);

  if (!((corr >= YAW_CORR_MAX_RPS && err > 0.0f) ||
        (corr <= -YAW_CORR_MAX_RPS && err < 0.0f)))
  {
    s_yaw_integ = clampf(s_yaw_integ + YAW_KI * err * CTRL_DT * (float)HEADING_DIV, -YAW_I_LIMIT, YAW_I_LIMIT);
  }
  s_yaw_wz = corr;
}

void app_ctrl_isr(void)
{
  uint32_t now = HAL_GetTick();

  /* encoder speed */
  for (int i = 0; i < 4; i++)
  {
    uint16_t cnt = (uint16_t)__HAL_TIM_GET_COUNTER(s_w[i].enc);
    int16_t d = (int16_t)(cnt - s_w[i].enc_last);
    s_w[i].enc_last = cnt;
    s_w[i].enc_acc += d;
  }

  static uint8_t win_div = 0;
  if (++win_div >= SPEED_WIN)
  {
    win_div = 0;
    for (int i = 0; i < 4; i++)
    {
      float raw = (float)s_w[i].enc_acc * s_cnt_to_mps * s_w[i].sign / ((float)SPEED_WIN * CTRL_DT);
      s_w[i].enc_acc = 0;
      s_w[i].v_meas += SPEED_LPF_ALPHA * (raw - s_w[i].v_meas);
    }
  }

  /* current recurrent facts */
  s_w[0].v_meas = clampf(s_w[0].v_meas, -40.0f, 40.0f);
  s_w[1].v_meas = clampf(s_w[1].v_meas, -40.0f, 40.0f);
  s_w[2].v_meas = clampf(s_w[2].v_meas, -40.0f, 40.0f);
  s_w[3].v_meas = clampf(s_w[3].v_meas, -40.0f, 40.0f);

  /* fault / safety */
  if (s_ch.enabled && (uint32_t)(now - s_ch.last_rx_ms) > LINK_TIMEOUT_MS)
  {
    s_ch.enabled = 0;
    s_ch.faults |= FAULT_LINK;
  }

  for (int i = 0; i < 4; i++)
  {
    float v_is = (float)s_adc_raw[s_adc_idx[i]] * ADC_VREF_V / 4096.0f;
    if (v_is > OVERCURRENT_A * ISEN_RSHUNT_OHM)
    {
      if (++s_oc_cnt[i] > OVERCURRENT_TICKS)
      {
        s_ch.faults |= FAULT_OVERCURRENT;
        s_ch.enabled = 0;
      }
    }
    else
    {
      s_oc_cnt[i] = 0;
    }
  }

  if (!s_ch.enabled || s_ch.estop || (s_ch.faults & (FAULT_OVERCURRENT | FAULT_ESTOP)) != 0U)
  {
    motors_off();
    s_yaw_integ = 0.0f;
    s_yaw_wz = 0.0f;
    s_tick++;
    return;
  }

  /* command ramp */
  s_vx_ref = slew_axis(s_vx_ref, clampf(s_ch.vx, -VX_MAX_MPS, VX_MAX_MPS), &s_ax, ACC_MAX_MPS2, JERK_MAX_MPS3);
  s_vy_ref = slew_axis(s_vy_ref, clampf(s_ch.vy, -VY_MAX_MPS, VY_MAX_MPS), &s_ay, ACC_MAX_MPS2, JERK_MAX_MPS3);
  float wz_tgt = clampf(s_ch.wz, -WZ_MAX_RPS, WZ_MAX_RPS);
  if (s_ch.mode == 1U && s_imu_ok) wz_tgt = 0.0f;
  s_wz_ref = slew_axis(s_wz_ref, wz_tgt, &s_aw, ANG_ACC_MAX, ANG_JERK_MAX);

  /* heading loop 100 Hz */
  if (++s_heading_div >= HEADING_DIV)
  {
    s_heading_div = 0;
    heading_step();
  }
  float wz = s_wz_ref + ((s_ch.mode == 1U && s_imu_ok) ? s_yaw_wz : 0.0f);
  wz = clampf(wz, -WZ_MAX_RPS, WZ_MAX_RPS);

  /* inverse kinematics LF RF LB RB */
  float L = KIN_L_M;
  float vr[4];
  vr[0] = s_vx_ref - s_vy_ref - wz * L;
  vr[1] = s_vx_ref + s_vy_ref + wz * L;
  vr[2] = s_vx_ref + s_vy_ref - wz * L;
  vr[3] = s_vx_ref - s_vy_ref + wz * L;

  float maxv = 0.0f;
  for (int i = 0; i < 4; i++) maxv = fmaxf(maxv, fabsf(vr[i]));
  if (maxv > WHEEL_MAX_MPS) for (int i = 0; i < 4; i++) vr[i] *= WHEEL_MAX_MPS / maxv;

  for (int i = 0; i < 4; i++)
  {
    float err = vr[i] - s_w[i].v_meas;
    float p = WHEEL_KP * err;
    float ff = vr[i] * WHEEL_FF_GAIN;
    float u = p + s_w[i].integ + ff;
    int8_t dir = (u >= 0.0f) ? 1 : -1;
    if (fabsf(u) > 1.0f) u = (float)dir;
    if (!((u >= 1.0f && err > 0.0f) || (u <= -1.0f && err < 0.0f)))
    {
      s_w[i].integ = clampf(s_w[i].integ + WHEEL_KI * err * CTRL_DT, -WHEEL_I_LIMIT, WHEEL_I_LIMIT);
    }
    pwm_apply(&s_w[i], clampf(u, -1.0f, 1.0f));
    s_w[i].duty = clampf(u, -1.0f, 1.0f);
  }

  /* feedback forward kinematics */
  s_fb.vx_cmd = s_vx_ref;
  s_fb.vy_cmd = s_vy_ref;
  s_fb.wz_cmd = wz;
  s_fb.vx_meas = (s_w[0].v_meas + s_w[1].v_meas + s_w[2].v_meas + s_w[3].v_meas) * 0.25f;
  s_fb.vy_meas = (-s_w[0].v_meas + s_w[1].v_meas + s_w[2].v_meas - s_w[3].v_meas) * 0.25f;
  s_fb.wz_meas = (-s_w[0].v_meas + s_w[1].v_meas - s_w[2].v_meas + s_w[3].v_meas) / (4.0f * L);
  for (int i = 0; i < 4; i++)
  {
    s_fb.w[i] = s_w[i].v_meas;
    s_fb.duty[i] = (uint8_t)(fabsf(s_w[i].duty) * 100.0f);
  }
  s_fb.yaw = s_yaw_rad;
  s_fb.faults = (uint16_t)s_ch.faults;
  s_tick++;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6) app_ctrl_isr();
}

/* ---------------- IMU (MPU6050 compatible) ---------------- */

static uint8_t imu_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
  return (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(IMU_ADDR_7B << 1), reg, I2C_MEMADD_SIZE_8BIT, buf, len, 10) == HAL_OK) ? 0 : 1;
}

static uint8_t imu_write(uint8_t reg, uint8_t v)
{
  return (HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(IMU_ADDR_7B << 1), reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) == HAL_OK) ? 0 : 1;
}

static uint8_t imu_init(void)
{
  uint8_t id = 0;
  if (imu_read(0x75, &id, 1) || id != 0x68) return 1;
  if (imu_write(0x6B, 0x80)) return 1;
  HAL_Delay(100);
  if (imu_write(0x6B, 0x01)) return 1;      /* PLL with X gyro */
  if (imu_write(0x1A, 0x03)) return 1;      /* DLPF */
  if (imu_write(0x1B, 0x08)) return 1;      /* +-500 dps */
  if (imu_write(0x1C, 0x00)) return 1;
  HAL_Delay(20);
  /* gyro bias */
  float acc = 0.0f;
  for (int i = 0; i < 50; i++)
  {
    uint8_t b[2];
    if (imu_read(0x47, b, 2)) return 1;
    acc += (float)get_i16(b) / IMU_GYRO_LSB_PER_DPS * DEG2RAD;
    HAL_Delay(2);
  }
  s_gyro_bias = acc / 50.0f;
  s_yaw_rad = 0.0f;
  return 0;
}

static void imu_task(uint32_t now)
{
  static uint32_t last = 0;
  static uint8_t ticks = 0;
  if ((now - last) < IMU_PERIOD_MS) return;
  last = now;

  if (!s_imu_ok)
  {
    if (ticks == 0)
    {
      if (imu_init() == 0)
      {
        s_imu_ok = 1;
        s_ch.faults &= ~FAULT_IMU;
      }
      else
      {
        s_ch.faults |= FAULT_IMU;
      }
    }
    if (ticks < 255) ticks++;
    if (ticks * IMU_PERIOD_MS >= IMU_RETRY_MS) ticks = 0;
    return;
  }

  uint8_t b[2];
  if (imu_read(0x47, b, 2) == 0)
  {
    float gz = (float)get_i16(b) / IMU_GYRO_LSB_PER_DPS * DEG2RAD - s_gyro_bias;
    s_gyro_z = gz;
    s_yaw_rad = wrap_pi(s_yaw_rad + gz * ((float)IMU_PERIOD_MS * 0.001f));
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  (void)pin;
}

/* ---------------- UART ---------------- */

static uint16_t s_rx_last_pos;

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance != USART3) return;
  uint16_t pos = (uint16_t)(Size % RX_DMA_SIZE);
  uint16_t p = s_rx_last_pos;
  uint16_t n = (pos >= p) ? (uint16_t)(pos - p) : (uint16_t)(RX_DMA_SIZE - p + pos);
  for (uint16_t k = 0; k < n; k++)
  {
    uint16_t nh = (uint16_t)((s_rx_head + 1U) % RX_RING_SIZE);
    if (nh != s_rx_tail)
    {
      s_rx_ring[s_rx_head] = s_rx_dma[p];
      s_rx_head = nh;
    }
    p = (uint16_t)((p + 1U) % RX_DMA_SIZE);
  }
  s_rx_last_pos = pos;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART3) return;
  s_rx_last_pos = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_dma, sizeof(s_rx_dma));
  __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
}

static void uart_send(uint8_t cmd, const uint8_t *pl, uint8_t len)
{
  if (huart3.gState != HAL_UART_STATE_READY) return;
  uint16_t n = frame_build(s_tx_buf, s_seq++, cmd, pl, len);
  HAL_UART_Transmit_DMA(&huart3, s_tx_buf, n);
}

/* ---------------- protocol dispatch ---------------- */

static void set_velocity(const uint8_t *p)
{
  s_ch.vx = (float)get_i16(&p[0]) * 0.001f;
  s_ch.vy = (float)get_i16(&p[2]) * 0.001f;
  s_ch.wz = (float)get_i16(&p[4]) * 0.001f;
  s_ch.mode = p[6] & 1U;
  s_ch.last_rx_ms = HAL_GetTick();
  s_ch.faults &= ~FAULT_LINK;
}

static void dispatch(uint8_t cmd, const uint8_t *p, uint8_t len)
{
  switch (cmd)
  {
  case CMD_SET_VELOCITY:
    if (len == 8U) set_velocity(p);
    break;
  case CMD_ENABLE:
    if (len == 1U)
    {
      if (s_ch.estop) break;
      s_ch.enabled = p[0] & 1U;
      s_ch.faults &= ~FAULT_LINK;
      s_ch.last_rx_ms = HAL_GetTick();
      if (s_ch.enabled)
      {
        s_ax = s_ay = s_aw = 0.0f;
        s_vx_ref = s_vy_ref = s_wz_ref = 0.0f;
        for (int i = 0; i < 4; i++) { s_w[i].integ = 0.0f; s_w[i].enc_acc = 0; }
      }
    }
    break;
  case CMD_ESTOP:
    s_ch.estop = 1;
    s_ch.enabled = 0;
    s_ch.faults |= FAULT_ESTOP;
    break;
  case CMD_CLEAR_FAULT:
    s_ch.estop = 0;
    s_ch.faults &= ~(FAULT_ESTOP | FAULT_OVERCURRENT | FAULT_LINK);
    for (int i = 0; i < 4; i++) s_oc_cnt[i] = 0;
    break;
  case CMD_SET_YAW_MODE:
    if (len == 3U)
    {
      s_ch.mode = p[0] & 1U;
      s_ch.yaw_target = (float)get_i16(&p[1]) * 0.01f * DEG2RAD;
      s_ch.last_rx_ms = HAL_GetTick();
    }
    break;
  default:
    break;
  }
}

static void parse_uart(void)
{
  static uint8_t st = 0;
  static uint8_t buf[64];
  static uint8_t idx = 0, need = 0, len = 0;
  while (s_rx_tail != s_rx_head)
  {
    uint8_t b = s_rx_ring[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % RX_RING_SIZE);
    switch (st)
    {
    case 0:
      if (b == 0xAA) st = 1;
      break;
    case 1:
      if (b == 0x55) st = 2;
      else if (b != 0xAA) st = 0;
      break;
    case 2:
      len = b;
      if (len > 48U) { st = 0; break; }
      buf[0] = len;
      need = (uint8_t)(len + 3U);
      idx = 1;
      st = 3;
      break;
    case 3:
      buf[idx++] = b;
      if (idx >= need) st = 4;
      break;
    case 4:
      buf[need] = b;
      st = 5;
      break;
    case 5:
    {
      buf[need + 1] = b;
      uint16_t c = crc16(buf, need);
      if ((uint16_t)(c & 0xFF) == buf[need] && (uint16_t)(c >> 8) == buf[need + 1])
      {
        dispatch(buf[2], &buf[3], buf[0]);
      }
      st = 0;
      break;
    }
    default:
      st = 0;
      break;
    }
  }
}

/* ---------------- CAN ---------------- */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan->Instance != CAN1) return;
  CAN_RxHeaderTypeDef hdr;
  uint8_t d[8];
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, d) != HAL_OK) return;
  uint8_t nh = (uint8_t)((s_can_head + 1U) % CAN_Q_SIZE);
  if (nh == s_can_tail) return;
  s_can_q[s_can_head].id = hdr.StdId;
  s_can_q[s_can_head].dlc = (uint8_t)hdr.DLC;
  memcpy(s_can_q[s_can_head].data, d, 8);
  s_can_head = nh;
}

static void parse_can(void)
{
  while (s_can_tail != s_can_head)
  {
    can_msg_t m = s_can_q[s_can_tail];
    s_can_tail = (uint8_t)((s_can_tail + 1U) % CAN_Q_SIZE);
    switch (m.id)
    {
    case CAN_ID_SET_VELOCITY:
      if (m.dlc >= 7U) set_velocity(m.data);
      break;
    case CAN_ID_ENABLE:
      if (m.dlc >= 1U) dispatch(CMD_ENABLE, m.data, 1U);
      break;
    case CAN_ID_ESTOP:
      dispatch(CMD_ESTOP, NULL, 0U);
      break;
    case CAN_ID_CLEAR_FAULT:
      dispatch(CMD_CLEAR_FAULT, NULL, 0U);
      break;
    case CAN_ID_SET_YAW_MODE:
      if (m.dlc >= 3U) dispatch(CMD_SET_YAW_MODE, m.data, 3U);
      break;
    default:
      break;
    }
  }
}

/* ---------------- app init / loop ---------------- */

void app_init(void)
{
  s_cnt_to_mps = (2.0f * PI_F * WHEEL_RADIUS_M) / ENC_CPR;

  /* LF: IN1=PA3(T5C4) IN2=PA2(T5C3) ENC=TIM2 */
  s_w[0].pwm = &htim5;  s_w[0].ch1 = TIM_CHANNEL_4; s_w[0].ch2 = TIM_CHANNEL_3; s_w[0].enc = &htim2; s_w[0].sign = ENC_SIGN_LF;
  /* RF: IN1=PC9(T8C4) IN2=PC8(T8C3) ENC=TIM4 */
  s_w[1].pwm = &htim8;  s_w[1].ch1 = TIM_CHANNEL_4; s_w[1].ch2 = TIM_CHANNEL_3; s_w[1].enc = &htim4; s_w[1].sign = ENC_SIGN_RF;
  /* LB: IN1=PB15(T12C2) IN2=PB14(T12C1) ENC=TIM1 */
  s_w[2].pwm = &htim12; s_w[2].ch1 = TIM_CHANNEL_2; s_w[2].ch2 = TIM_CHANNEL_1; s_w[2].enc = &htim1; s_w[2].sign = ENC_SIGN_LB;
  /* RB: IN1=PC6(T8C1) IN2=PC7(T8C2) ENC=TIM3 */
  s_w[3].pwm = &htim8;  s_w[3].ch1 = TIM_CHANNEL_1; s_w[3].ch2 = TIM_CHANNEL_2; s_w[3].enc = &htim3; s_w[3].sign = ENC_SIGN_RB;

  /* ISEN raw index per wheel: PC0/PC1/PC2/PC3 from assets order */
  s_adc_idx[0] = 1; /* LF -> PC1 */
  s_adc_idx[1] = 2; /* RF -> PC2 */
  s_adc_idx[2] = 3; /* LB -> PC3 */
  s_adc_idx[3] = 0; /* RB -> PC0 */

  memset((void *)&s_ch, 0, sizeof(s_ch));
  s_ch.yaw_target = 0.0f;
  s_fb.faults = 0;

  /* encoders */
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  __HAL_TIM_SET_COUNTER(&htim1, 0);
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  __HAL_TIM_SET_COUNTER(&htim3, 0);
  __HAL_TIM_SET_COUNTER(&htim4, 0);
  for (int i = 0; i < 4; i++) s_w[i].enc_last = 0;

  /* PWM start at 0 */
  motors_off();
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);

  /* ADC */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_raw, 4);

  /* UART */
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_dma, RX_DMA_SIZE);
  __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);

  /* CAN */
  CAN_FilterTypeDef f = {0};
  f.FilterBank = 0;
  f.FilterMode = CAN_FILTERMODE_IDMASK;
  f.FilterScale = CAN_FILTERSCALE_32BIT;
  f.FilterIdHigh = 0;
  f.FilterIdLow = 0;
  f.FilterMaskIdHigh = 0;
  f.FilterMaskIdLow = 0;
  f.FilterFIFOAssignment = CAN_RX_FIFO0;
  f.FilterActivation = ENABLE;
  f.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan1, &f) == HAL_OK)
  {
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_TX_MAILBOX_EMPTY);
  }

  /* IMU */
  s_imu_ok = (imu_init() == 0) ? 1 : 0;
  if (!s_imu_ok) s_ch.faults |= FAULT_IMU;

  MX_IWDG_Init();

  HAL_TIM_Base_Start_IT(&htim6);
}

static void send_state(void)
{
  uint8_t pl[29];
  uint16_t i = 0;
  pl[i++] = s_ch.enabled ? 1U : 0U;
  pl[i++] = (uint8_t)(s_fb.faults & 0xFF);
  pl[i++] = (uint8_t)(s_fb.faults >> 8);
  put_i16(&pl[i], (int16_t)(s_fb.vx_cmd * 1000.0f)); i += 2;
  put_i16(&pl[i], (int16_t)(s_fb.vy_cmd * 1000.0f)); i += 2;
  put_i16(&pl[i], (int16_t)(s_fb.wz_cmd * 1000.0f)); i += 2;
  put_i16(&pl[i], (int16_t)(s_fb.vx_meas * 1000.0f)); i += 2;
  put_i16(&pl[i], (int16_t)(s_fb.vy_meas * 1000.0f)); i += 2;
  put_i16(&pl[i], (int16_t)(s_fb.wz_meas * 1000.0f)); i += 2;
  for (int k = 0; k < 4; k++) { put_i16(&pl[i], (int16_t)(s_fb.w[k] * 1000.0f)); i += 2; }
  put_i16(&pl[i], (int16_t)(s_fb.yaw / DEG2RAD * 100.0f)); i += 2;
  pl[i++] = s_fb.duty[0];
  pl[i++] = s_fb.duty[1];
  pl[i++] = s_fb.duty[2];
  pl[i++] = s_fb.duty[3];
  uart_send(CMD_STATE, pl, i);
}

void app_loop(void)
{
  uint32_t t_tele = 0, t_led = 0;
  for (;;)
  {
    uint32_t now = HAL_GetTick();
    imu_task(now);
    parse_uart();
    parse_can();
    if ((now - t_tele) >= 10U)
    {
      t_tele = now;
      send_state();
    }
    if ((now - t_led) >= 500U)
    {
      t_led = now;
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }
    HAL_IWDG_Refresh(&hiwdg);
    osDelay(1);
  }
}

/* FreeRTOS hooks */
void vApplicationStackOverflowHook(void *xTask, char *pcTaskName)
{
  (void)xTask; (void)pcTaskName;
  motors_off();
  for (;;) { __NOP(); }
}

void vApplicationMallocFailedHook(void)
{
  for (;;) { __NOP(); }
}
