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

#define BIG_YAW_CONTROL_PERIOD_MS 2U
#define BIG_YAW_CONTROL_MAX_GAP_MS 20U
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
#define BIG_YAW_CAN 2U
#define BIG_YAW_FEEDBACK_ID 0x000U
#define BIG_YAW_REDUCTION_RATIO 10.0f
#define BIG_YAW_DRIVER_VMAX_RAD_S 30.0f
#define BIG_YAW_DIRECTION 1
#define BIG_YAW_MECHANICAL_ZERO_XOUT_RAD (0.1142520905f)

/* 上板直控 CAN2 大 Yaw（DM-J4310 速度模式）：
 * - 追随模式直接以小 Yaw 编码器角为误差，经单处连续软死区后做比例控制；
 * - 去掉 10ms 离散伪微分(-Kd*v)与死区反向急刹，靠驱动器内部速度环提供阻尼；
 * - 对前馈做一阶低通、对最终速度指令做加速度限幅，适配大 Yaw 载弹大惯量。 */
#define BIG_YAW_ANGLE_KP 1.6f
/* Mode 3 全向搜寻专用比例增益（仍受加速度与速度上限保护），兼顾大角度转头干脆收尾与零过冲。 */
#define BIG_YAW_SEARCH_KP 9.0f
#define BIG_YAW_SEARCH_SETTLE_RAD 0.13962634f       /* 8°：到位重锁误差门限 */
#define BIG_YAW_SEARCH_RETARGET_RAD 0.52359878f     /* 30°：保留兼容宏 */
#define BIG_YAW_SEARCH_BRAKE_ACCEL_RAD_S2 10.0f     /* Mode 3 平方根制动包络减速度（rad/s^2），为 18 rad/s^2 斜坡与满弹滞后留余量 */
#define BIG_YAW_SEARCH_RELATCH_MAX_RATE_RAD_S 0.5f  /* Mode 3 停稳判据：世界系角速度上限（rad/s） */
#define BIG_YAW_SEARCH_RELATCH_HOLD_MS 120U         /* Mode 3 停稳后等待 120 ms 再允许重锁，冲刷 30fps+推理延迟旧帧 */
#define BIG_YAW_SPEED_MAX_RAD_S 15.0f
/* 速度前馈增益（0.75：为载弹大惯量速度环滞后留出阻尼余量，减轻急停过冲）。 */
#define BIG_YAW_RATE_FF_KV 0.75f
/* 手动/视觉前馈限幅，与大 Yaw 输出上限 BIG_YAW_SPEED_MAX_RAD_S 解耦。 */
#define BIG_YAW_RATE_FF_MAX_RAD_S 12.0f
/* 小陀螺底盘反向补偿上限（rad/s）。 */
#define BIG_YAW_SPIN_RATE_FF_MAX_RAD_S 12.0f
#define BIG_YAW_FF_WAKE_RATE_RAD_S 0.15f
/* 连续软死区（12°）：|e|<=d 时有效误差为 0，超过 d 后从 0 平滑线性增长，无边界阶跃，
 * 让小 Yaw（±70°行程）充分吸收对方小陀螺切板等高频微摆，防止大 Yaw 频繁抖动。 */
#define BIG_YAW_SOFT_DEADBAND_RAD 0.20943951f
/* 大 Yaw 起步加速限幅（rad/s^2）：适配弹丸存放在大 Yaw 上的大惯量，同时覆盖小陀螺 3.6 rad/s^2 斜坡。 */
#define BIG_YAW_ACCEL_MAX_RAD_S2 12.0f
/* 大 Yaw 减速/反向刹车限幅（rad/s^2）：温和收尾兼顾干脆响应与不拍出机械回弹震荡。 */
#define BIG_YAW_DECEL_MAX_RAD_S2 18.0f
/* 手动/视觉速度前馈一阶低通时间常数（s），兼顾抑制松杆冲击与抑制切向抖动。 */
#define BIG_YAW_FF_LPF_TAU_S 0.035f
/* 底盘实测 IMU 角加速度超前补偿（方案 2）：v_comp = -wz_imu - K_lead * alpha_imu_lpf，
 * 配合下板 2ms(500Hz) 上报，兼顾主动小陀螺变速与被动受撞击角加速度补偿。 */
#define BIG_YAW_CHASSIS_ACCEL_LEAD_S 0.04f
#define BIG_YAW_CHASSIS_ACCEL_LPF_TAU_S 0.02f
#define BIG_YAW_CHASSIS_ACCEL_MAX_RAD_S2 15.0f
#define BIG_YAW_MOTOR_SIGN (CHASSIS_GIMBAL_YAW_SIGN * BIG_YAW_DIRECTION)
_Static_assert(BIG_YAW_SOFT_DEADBAND_RAD >= 0.0f, "soft deadband must be non-negative");
_Static_assert(BIG_YAW_SEARCH_BRAKE_ACCEL_RAD_S2 >= 0.0f, "search brake accel must be non-negative");
_Static_assert(BIG_YAW_ACCEL_MAX_RAD_S2 > 0.0f, "accel limit must be positive");
_Static_assert(BIG_YAW_DECEL_MAX_RAD_S2 >= BIG_YAW_ACCEL_MAX_RAD_S2,
               "decel limit must be at least accel limit");
_Static_assert(BIG_YAW_FF_LPF_TAU_S >= 0.0f, "ff lpf tau must be non-negative");
_Static_assert(BIG_YAW_CHASSIS_ACCEL_LEAD_S >= 0.0f, "chassis accel lead must be non-negative");

#define BIG_YAW_HOME_KP 4.0f
#define BIG_YAW_HOME_MAX_RATE_RAD_S 1.0f
#define BIG_YAW_HOME_TOLERANCE_RAD 0.052359878f
#define BIG_YAW_HOME_STOP_RATE_RAD_S 0.50f
#define BIG_YAW_HOME_SETTLE_MS 50U
#define BIG_YAW_HOME_TIMEOUT_MS 10000U
#define BIG_YAW_STATE_COMMAND_PERIOD_MS 100U
/* DM4310 通讯丢失（0x0D）等可恢复故障自动清错最小间隔（ms）。 */
#define BIG_YAW_FAULT_CLEAR_PERIOD_MS 200U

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
    uint32_t tx_fail_count;
    uint32_t offline_count;
    uint8_t driver_state;
    uint8_t last_fault_state;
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
