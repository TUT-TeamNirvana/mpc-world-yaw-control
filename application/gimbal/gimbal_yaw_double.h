#ifndef GIMBAL_YAW_DOUBLE_H
#define GIMBAL_YAW_DOUBLE_H

#include <stdbool.h>
#include <stdint.h>

/* 下板大 Yaw 使用 DM-J4310-2EC 驱动器原生速度模式。 */
#ifndef GIMBAL_YAW_DOUBLE_ENABLE
#define GIMBAL_YAW_DOUBLE_ENABLE 0
#endif
#ifndef BIG_YAW_OUTPUT_ENABLE
#define BIG_YAW_OUTPUT_ENABLE 1
#endif

#define BIG_YAW_CONTROL_PERIOD_MS 10U
#define BIG_YAW_CONTROL_MAX_GAP_MS 30U
/* DM4310 约 10 ms 回一次反馈，而通用在线判定门限也是 10 ms（MOTOR_STABLE_RUNNING_TIME），
 * 1 ms 抖动就会误判离线一拍，进而让上板清零小陀螺。离线必须持续超过该时间才算真离线。 */
#define BIG_YAW_ONLINE_DEBOUNCE_MS 50U

/* pitch 上电回水平：IMU 俯仰角与俯仰角速度持续在容差内 SETTLE_MS 才算回到 FLU 水平。 */
#ifndef DOUBLE_YAW_PITCH_HOME_TOLERANCE_RAD
#define DOUBLE_YAW_PITCH_HOME_TOLERANCE_RAD 0.02f
#endif
#ifndef DOUBLE_YAW_PITCH_HOME_STOP_RATE_RAD_S
#define DOUBLE_YAW_PITCH_HOME_STOP_RATE_RAD_S 0.05f
#endif
#ifndef DOUBLE_YAW_PITCH_HOME_SETTLE_MS
#define DOUBLE_YAW_PITCH_HOME_SETTLE_MS 150U
#endif

#define BIG_YAW_ID 5U
#define BIG_YAW_CAN 1U
#define BIG_YAW_FEEDBACK_ID 0x000U
#define BIG_YAW_REDUCTION_RATIO 10.0f
#define BIG_YAW_DRIVER_VMAX_RAD_S 30.0f
#define BIG_YAW_DIRECTION 1
#define BIG_YAW_MECHANICAL_ZERO_XOUT_RAD (-0.0859029293f)

/* 速度 = Kp×编码器差 − Kd×关节速度 + Kff×小Yaw期望角速度。
 * 等效比例增益 Kp/(1+Kd) 须落在稳定区内：Kp=6/Kd=0.1 → 5.45 会在 ~3.3Hz 起振；
 * Kp=2.5/Kd=0.1 → 2.27（昨日 Kp=6/Kd=1.5 的 2.4 已验证稳定）。
 * 匀速追随稳态误差 ≈ (1+Kd−Kff)/Kp·ω。 */
#define BIG_YAW_ANGLE_KP 2.8f
#define BIG_YAW_ANGLE_KD 0.6f
#define BIG_YAW_SPEED_MAX_RAD_S 15.0f
/* 前馈增益。稳态滞后 ∝ (1+Kd−Kff)，Kd=0.3 时 Kff=1.3 为理论完全抵消点；
 * 0.95→1.15 使滞后降到约 43%，留 0.15 余量避免反转时过冲。 */
#define BIG_YAW_RATE_FF_KV 1.15f
/* 手动/视觉前馈限幅，与大 Yaw 输出上限 BIG_YAW_SPEED_MAX_RAD_S 解耦。 */
#define BIG_YAW_RATE_FF_MAX_RAD_S 12.0f
/* 小陀螺反向前馈 = -wz·(1+Kd)/KV，1.2 转/秒(7.54 rad/s) 时约 10.3 rad/s，需单独放宽上限；
 * 否则前馈被压住、大 Yaw 追不上，小 Yaw 编码器被持续推向限位。输出仍受 BIG_YAW_SPEED_MAX_RAD_S 限幅。 */
#define BIG_YAW_SPIN_RATE_FF_MAX_RAD_S 12.0f
#define BIG_YAW_FF_WAKE_RATE_RAD_S 0.15f
/* 小 Yaw 编码器死区：进入 ±2° 后大 Yaw 停止跟随；须超过 ±4° 才再追，
 * 避开静止微抖/机械回差，同时保证镜头转动时大 Yaw 及时跟随。 */
#define BIG_YAW_FOLLOW_DEADBAND_RAD 0.034906585f       /* 2° 进入 */
#define BIG_YAW_FOLLOW_DEADBAND_OUT_RAD 0.069813170f   /* 4° 退出 */
#define BIG_YAW_MOTOR_SIGN (CHASSIS_GIMBAL_YAW_SIGN * BIG_YAW_DIRECTION)
_Static_assert(BIG_YAW_FOLLOW_DEADBAND_RAD > 0.0f, "deadband must be positive");
_Static_assert(BIG_YAW_FOLLOW_DEADBAND_OUT_RAD > BIG_YAW_FOLLOW_DEADBAND_RAD,
               "deadband-out must be wider than deadband");

#define BIG_YAW_HOME_KP 4.0f
#define BIG_YAW_HOME_MAX_RATE_RAD_S 1.0f
#define BIG_YAW_HOME_TOLERANCE_RAD 0.052359878f
#define BIG_YAW_HOME_STOP_RATE_RAD_S 0.50f
#define BIG_YAW_HOME_SETTLE_MS 50U
#define BIG_YAW_HOME_TIMEOUT_MS 10000U
#define BIG_YAW_STATE_COMMAND_PERIOD_MS 100U

typedef enum {
    BIG_YAW_HOME_WAIT = 0,
    BIG_YAW_HOME_CENTER = 3,
    BIG_YAW_HOME_READY,
    BIG_YAW_HOME_ERROR
} BigYawHomeState_e;

typedef struct {
    float chassis_rate_rad_s;
    float relative_angle_rad;
    float platform_rate_rad_s;
    float accumulated_angle_rad;
    float target_rad;
    float reference_rad;
    float angle_error_rad;       /* Wrap(cmd_rel - meas_rel)，PD 输入 */
    float joint_vel_rad_s;       /* 关节角速度反馈（电机符号已折算） */
    float rate_ff_rad_s;         /* 上板下发的小 Yaw 运动方向速度前馈 */
    float p_term_rad_s;          /* Kp * angle_error */
    float d_term_rad_s;          /* −Kd * joint_vel */
    float ff_term_rad_s;         /* Kff * rate_ff */
    float pid_raw_rad_s;         /* P+D+FF 限幅前 */
    float joint_rate_target_rad_s; /* 限幅后输出 → 驱动器速度指令 */
    float motor_rate_target_rad_s;
    uint32_t last_update_ms;
    uint8_t driver_state;
    uint8_t home_state;
    uint8_t home_fault; /* 1: 回零超时，3: 回零期间 CAN 发送失败。 */
    bool initialized;
    bool configured;
    bool peer_online;
    bool peer_seen;
    bool motor_online;
    bool imu_ready;
    bool command_valid;
    bool ready;
    bool armed;
    bool timing_ok;
    bool tx_ok;
    bool follow_hold;            /* 死区内停跟 */
    bool rate_limited;           /* |pid_raw| 触达 SPEED_MAX */
} GimbalYawDoubleDebug_t;

bool GimbalYawDoubleReadDebug(GimbalYawDoubleDebug_t *out);

#endif /* GIMBAL_YAW_DOUBLE_H */
