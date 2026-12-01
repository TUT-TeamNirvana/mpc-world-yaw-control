#include "robot_param.h"
#if CHASSIS_TYPE == CHASSIS_OMNI_WHEEL
#include "chassis_telemetry.h"
#include "chassis_omni.h"
#include "SEGGER_RTT.h"
#include "main.h"
#include <stddef.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(ChassisTelemetryFrame_t) == 428 && offsetof(ChassisTelemetryFrame_t, crc32) == 424,
               "Telemetry wire layout changed");
_Static_assert(CHASSIS_TELEMETRY_PERIOD_MS >= 2U, "Telemetry cannot be faster than the control task");
extern Chassis_s chassis;
extern PID_t chassis_pid;
extern float chassis_feedforward[4];
ChassisTelemetryDebug_t chassis_telemetry_debug;
static char up_buffer[8192];
static uint32_t previous_ms;
static ChassisTelemetryFrame_t frame;

/* IEEE CRC32，与Python zlib.crc32一致，用于发现断帧、错位和损坏。 */
static uint32_t FrameCRC(const uint8_t *p, unsigned size)
{
    uint32_t crc = 0xFFFFFFFFU;
    while (size--)
    {
        crc ^= *p++;
        for (unsigned n = 0; n < 8; n++)
            crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
    }
    return ~crc;
}

void ChassisTelemetryInit(void)
{
    memset(&chassis_telemetry_debug, 0, sizeof(chassis_telemetry_debug));
    previous_ms = HAL_GetTick();
    /* 通道0留给原日志；通道1整帧非阻塞写入，禁止WAIT或部分裁剪模式。 */
    if (SEGGER_RTT_ConfigUpBuffer(1, "chassis_pid_v5", up_buffer, sizeof(up_buffer),
                                 SEGGER_RTT_MODE_NO_BLOCK_SKIP) < 0)
        chassis_telemetry_debug.init_failed = 1;
}

void ChassisTelemetrySample(void)
{
    uint32_t now = HAL_GetTick();
    if (chassis_telemetry_debug.init_failed || (uint32_t)(now - previous_ms) < CHASSIS_TELEMETRY_PERIOD_MS)
        return;
    previous_ms = now;
    ChassisStatus_t status;
    if (!ChassisReadStatus(&status)) return;
    memset(&frame, 0, sizeof(frame));
    frame.magic = 0x31444950U;
    frame.size = sizeof(frame);
    frame.version = 5;
    frame.wheels = 4;
    frame.sequence = chassis_telemetry_debug.sequence++;
    frame.tick_ms = now;
    frame.dropped = chassis_telemetry_debug.dropped;
    frame.mode = status.mode;
    frame.armed = status.armed;
    frame.reason = status.reason;
    frame.limited = chassis_control_debug.output_limited;
    frame.body_reference[0] = chassis.reference.vx;
    frame.body_reference[1] = chassis.reference.vy;
    frame.body_reference[2] = chassis.reference.wz;
    frame.yaw_requested = chassis_control_debug.yaw_requested;
    frame.yaw_measured = chassis_control_debug.yaw_measured;
    /* w1..w4固定对应电机ID1..ID4。每帧上传全部四轮，PC的--wheel只选择显示。
     * current_raw是限幅后的电流指令(PID输出)，不是电调反馈的实测电流。 */
    for (unsigned i = 0; i < 4; i++)
    {
        const pid_type_def *pid = &chassis_pid.wheel_velocity[i];
        const float values[11] = {chassis.set[i], chassis.wheel[i].fdb.vel,
            chassis.feedback[i], chassis.wheel[i].set.curr, pid->Pout, pid->Iout, pid->Dout,
            chassis_feedforward[i], pid->Kp, pid->Ki, pid->Kd};
        memcpy(frame.wheel[i], values, sizeof(values));
    }
    /* v5仅改变filter语义，帧尺寸保持428字节；参数读取运行时PID值。 */
    const float outer[15] = {chassis_control_debug.heading_target, chassis_control_debug.heading_actual,
        chassis_control_debug.heading_error, chassis_control_debug.yaw_correction,
        chassis_control_debug.yaw_integral, chassis_control_debug.heading_hold,
        status.imu_ready, CHASSIS_YAW_RATE_ENABLE, chassis_pid.yaw_rate.Kp,
        chassis_pid.yaw_rate.Ki, chassis_pid.yaw_rate.max_out, chassis_pid.heading.Kp,
        chassis_pid.heading.max_out, chassis_control_debug.heading_rate,
        chassis_control_debug.yaw_limited || chassis_control_debug.output_limited};
    memcpy(frame.outer, outer, sizeof(outer));
    /* v5显式区分整车(m/s)^2与历史轮速(rad/s)^2，避免旧日志误读。 */
    frame.filter[0] = CHASSIS_BODY_KF_ENABLE;
    frame.filter[1] = CHASSIS_BODY_KF_Q;
    frame.filter[2] = CHASSIS_BODY_KF_R;
    frame.filter[3] = CHASSIS_BODY_KF_P0;
    memcpy(&frame.filter[4], chassis_body_kalman_debug, sizeof(chassis_body_kalman_debug));
    frame.filter[8] = CHASSIS_CONTROL_PERIOD_MS;
    frame.filter[9] = 1; // scope=1: Vx/Vy only
    frame.filter[10] = frame.filter[11] = NAN;
    const float body[24] = {chassis.reference_rc.vx, chassis.reference_rc.vy, chassis.reference_rc.wz,
        chassis.feedback_body.vx, chassis.feedback_body.vy, chassis.feedback_body.wz,
        chassis.feedback_body_filtered.vx, chassis.feedback_body_filtered.vy, chassis.feedback_body_filtered.wz,
        chassis_control_debug.body_vx_correction, chassis_control_debug.body_vy_correction,
        KP_CHASSIS_BODY_VEL, KI_CHASSIS_BODY_VEL, MAX_OUT_CHASSIS_BODY_VEL, MAX_IOUT_CHASSIS_BODY_VEL,
        NAN, CHASSIS_BODY_VEL_PERIOD_MS, CHASSIS_BODY_VEL_ENABLE, // 旧低通alpha已取消
        chassis_pid.body_velocity[0].Pout, chassis_pid.body_velocity[0].Iout,
        chassis_pid.body_velocity[1].Pout, chassis_pid.body_velocity[1].Iout,
        chassis_control_debug.body_limited, chassis_control_debug.body_valid};
    memcpy(frame.body, body, sizeof(body));
    frame.crc32 = FrameCRC((const uint8_t *)&frame, offsetof(ChassisTelemetryFrame_t, crc32));
    if (SEGGER_RTT_Write(1, &frame, sizeof(frame)) == sizeof(frame))
        chassis_telemetry_debug.sent++;
    else
        chassis_telemetry_debug.dropped++;
}
#endif
