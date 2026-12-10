#ifndef APPLICATION_POWER_MODULE_POWER_H
#define APPLICATION_POWER_MODULE_POWER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define POWER_MOTOR_COUNT 4U

#define POWER_M3508_REDUCTION_RATIO_DEFAULT      19.2f
#define POWER_M3508_TORQUE_CONSTANT_DEFAULT      0.30f  /* 已含 19.2:1 减速箱的 M3508 输出轴转矩常数 (N·m/A) */
#define POWER_M3508_CURRENT_AMP_MAX_DEFAULT      20.0f
#define POWER_M3508_CURRENT_COMMAND_MAX_DEFAULT  16384

#ifndef POWER_ENERGY_CAP_SURVIVAL_RAW
/* 0x051 cap_energy raw value: at/below this point no extra cap power is allowed. */
#define POWER_ENERGY_CAP_SURVIVAL_RAW 100U
#endif
#ifndef POWER_ENERGY_CAP_FULL_RAW
/* High-energy target which leaves headroom for regenerative energy. */
#define POWER_ENERGY_CAP_FULL_RAW 230U
#endif
#ifndef POWER_ENERGY_MAX_CAP_DISCHARGE_W
/* Maximum power added above the referee/base chassis power limit. */
#define POWER_ENERGY_MAX_CAP_DISCHARGE_W 200.0f
#endif

typedef struct
{
    /* P = tau*w + k1*abs(w) + k2*tau^2 + p0/4. */
    float k1;
    float k2;
    float p0;
    float power_limit_w;
    float reduction_ratio;
    float torque_constant_nm_per_a;
    float motor_current_max_a;
    int16_t current_command_max;
    /* Current-command units per motor-rpm error. */
    float speed_kp[POWER_MOTOR_COUNT];
    float error_proportional_threshold_rad_s;
    float error_full_threshold_rad_s;
} PowerControllerConfig;

typedef struct
{
    float target_rpm[POWER_MOTOR_COUNT];
    float speed_rpm[POWER_MOTOR_COUNT];
    int16_t current_command[POWER_MOTOR_COUNT];
} PowerControllerInput;

typedef struct
{
    int16_t current_command[POWER_MOTOR_COUNT];
    float motor_power_w[POWER_MOTOR_COUNT];
    float power_before_w;
    float power_after_w;
    float target_scale;
    float scaled_target_rpm[POWER_MOTOR_COUNT];
    float quadratic_a;
    float quadratic_b;
    float quadratic_c;
    float discriminant;
    float motor_quadratic_a[POWER_MOTOR_COUNT];
    float motor_quadratic_b[POWER_MOTOR_COUNT];
    float motor_quadratic_c[POWER_MOTOR_COUNT];
    float motor_discriminant[POWER_MOTOR_COUNT];
    float command_power_w[POWER_MOTOR_COUNT];
    float allocated_power_w[POWER_MOTOR_COUNT];
    float power_weight[POWER_MOTOR_COUNT];
    float error_confidence;
    float allocatable_power_w;
    uint8_t limited;
    uint8_t feasible;
} PowerControllerOutput;

typedef struct
{
    float referee_power_limit_w;
    float requested_power_w;
    float power_upper_limit_w;
    float full_max_power_w;
    float base_max_power_w;
    float final_power_limit_w;
    float energy_feedback;
    float measured_chassis_power_w;
    float base_pd_output_w;
    float full_pd_output_w;
    uint16_t referee_energy_buffer;
    uint16_t cap_reported_power_limit_w;
    uint8_t cap_energy;
    uint8_t cap_status_flags;
    uint8_t cap_feedback_valid;
    uint8_t referee_feedback_valid;
    uint8_t using_cap_energy;
    uint8_t boost_enabled;
} PowerEnergyStatus;

typedef float (*PowerPidCalculateFn)(
    void *context, size_t motor_index, float feedback_rpm, float scaled_target_rpm);

void PowerControllerConfigDefault(PowerControllerConfig *config);
float PowerRpmToOutputRadPerSec(const PowerControllerConfig *config, float motor_rpm);
float PowerCurrentCommandToTorque(const PowerControllerConfig *config, int16_t current_command);
float PowerComputeSingleMotor(
    const PowerControllerConfig *config, int16_t current_command, float motor_rpm);
float PowerComputeTotal(
    const PowerControllerConfig *config,
    const int16_t current_command[POWER_MOTOR_COUNT],
    const float motor_rpm[POWER_MOTOR_COUNT]);
void PowerControllerApply(
    const PowerControllerConfig *config,
    const PowerControllerInput *input,
    PowerPidCalculateFn pid_calculate,
    void *pid_context,
    PowerControllerOutput *output);

typedef struct
{
    float lambda;
    float covariance[2][2];
    float parameter[2];
} PowerRls;

void PowerRlsInit(PowerRls *rls, float delta, float lambda, float k1, float k2);
void PowerRlsReset(PowerRls *rls, float delta, float k1, float k2);
void PowerRlsUpdate(PowerRls *rls, const float sample[2], float measured_loss_w);

/* Project adapter. Called after ChassisConsole() and before ChassisSendCmd(). */
void ChassisPowerLimit(void);
const PowerControllerOutput *PowerLimitGetDebug(void);
const PowerEnergyStatus *PowerEnergyGetDebug(void);
/* Enabled by default. Disable to request referee/base power except when draining a full cap. */
void PowerEnergySetBoostEnabled(uint8_t enabled);

#ifdef __cplusplus
}
#endif

#endif
