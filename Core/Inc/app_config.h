#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* control */
#define CTRL_HZ                 1000.0f
#define CTRL_DT                 (1.0f / CTRL_HZ)
#define HEADING_DIV             10U
#define SPEED_WIN               10U
#define SPEED_LPF_ALPHA         0.5f
#define SPEED_TAU_S             0.02f

/* mechanics (calibrate) */
#define WHEEL_RADIUS_M          0.040f
#define ENC_CPR                 1560.0f
#define KIN_L_M                 0.150f
#define WHEEL_MAX_MPS           1.0f

/* limits */
#define VX_MAX_MPS              1.2f
#define VY_MAX_MPS              1.2f
#define WZ_MAX_RPS              6.0f
#define YAW_CORR_MAX_RPS        2.5f

/* ramp */
#define ACC_MAX_MPS2            2.5f
#define JERK_MAX_MPS3           40.0f
#define ANG_ACC_MAX             12.0f
#define ANG_JERK_MAX            80.0f

/* wheel PI */
#define WHEEL_KP                3.2f
#define WHEEL_KI                12.0f
#define WHEEL_I_LIMIT           0.35f
#define WHEEL_FF_GAIN           (1.0f / WHEEL_MAX_MPS)
#define WHEEL_DEADZONE          0.03f

/* heading PI */
#define YAW_KP                  1.8f
#define YAW_KI                  0.3f
#define YAW_I_LIMIT             1.0f

/* current sense */
#define ISEN_RSHUNT_OHM         0.15f
#define ADC_VREF_V              3.3f
#define OVERCURRENT_A           1.8f
#define OVERCURRENT_TICKS       50U

/* safety */
#define LINK_TIMEOUT_MS         200U
#define IMU_ADDR_7B             0x68U
#define IMU_GYRO_LSB_PER_DPS    65.5f
#define IMU_PERIOD_MS           2U
#define IMU_RETRY_MS            500U

/* encoder polarity (calibrate) */
#define ENC_SIGN_LF             1.0f
#define ENC_SIGN_RF             1.0f
#define ENC_SIGN_LB             1.0f
#define ENC_SIGN_RB             1.0f

/* protocol */
#define CMD_SET_VELOCITY        0x01U
#define CMD_ENABLE              0x02U
#define CMD_ESTOP               0x03U
#define CMD_CLEAR_FAULT         0x04U
#define CMD_SET_YAW_MODE        0x07U
#define CMD_STATE               0x81U
#define CMD_ACK                 0x83U

#define CAN_ID_SET_VELOCITY     0x100U
#define CAN_ID_ENABLE           0x101U
#define CAN_ID_ESTOP            0x102U
#define CAN_ID_CLEAR_FAULT      0x103U
#define CAN_ID_SET_YAW_MODE     0x104U

/* fault bits */
#define FAULT_IMU               (1UL << 0)
#define FAULT_LINK              (1UL << 1)
#define FAULT_ESTOP             (1UL << 2)
#define FAULT_OVERCURRENT       (1UL << 3)

#endif /* APP_CONFIG_H */
