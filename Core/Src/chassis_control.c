#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "chassis_config.h"
#include "chassis_control.h"
#include "chassis_link.h"
#include "cmsis_os.h"
#include "ctrl.h"
#include "debug_link.h"
#include "imu_serial.h"
#include "main.h"
#include "motor_power.h"
#include "pitch_motor.h"
#include "stm32h7xx_ll_iwdg.h"
#include "usbd_def.h"
#include "vision_config.h"
#include "vision_link.h"
#include "ws2812_led.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

#define WHEEL_COUNT 4U
#define C620_FEEDBACK_BASE 0x200U
#define ENCODER_COUNTS 8192U
#define DM_POSITION_RADIANS_PER_COUNT (2.0f * CHASSIS_YAW_POSITION_MAX_RAD / 65535.0f)
#define CONTROL_PERIOD_MS 1U
#define CONTROL_DT (0.001f * CONTROL_PERIOD_MS)
#define POWER_SETTLE_MS 150U
#define WATCHDOG_RELOAD 999U /* (999 + 1) * 4 / nominal 32 kHz = 125 ms. */
#define CAMERA_YAW_ACTIVE (CHASSIS_CAMERA_YAW_ENABLE && !CHASSIS_PI_TUNING_ENABLE)
#define PI_F 3.14159265f
#define TWO_PI_F 6.28318531f
#define DEG_TO_RAD_F (PI_F / 180.0f)
#define RAD_TO_DEG_F (180.0f / PI_F)
#define COUNTS_PER_RAD_F (8192.0f / TWO_PI_F)
#define ROTOR_RAD_PER_COUNT (TWO_PI_F / 8192.0f)
#define RPM_TO_RADS_F (TWO_PI_F / 60.0f)
#define M3508_GEAR_RATIO (3591.0f / 187.0f)
#define SQRT2_F 1.41421356f
#define OMNI_WHEEL_RADIUS_M 0.076f
/* Single-wheel rim speed (m/s) per M3508 rotor RPM. */
#define WHEEL_RIM_MPS_PER_ROTOR_RPM ((TWO_PI_F * OMNI_WHEEL_RADIUS_M) / (60.0f * M3508_GEAR_RATIO))
/* X-type 45-deg omni-wheel chassis translation speed (m/s) per axis-component rotor RPM:
   v_wheel = (vx +/- vy) / sqrt(2)  <=>  v_chassis = sqrt(2) * v_wheel_proj. */
#define MPS_PER_ROTOR_RPM (SQRT2_F * WHEEL_RIM_MPS_PER_ROTOR_RPM)

typedef struct
{
    uint8_t node;
    float forward;
    float left;
    float turn;
} WheelConfig_t;

typedef enum
{
    DRIVE_READY,
    DRIVE_ACTIVE,
    DRIVE_BRAKING
} DrivePhase_t;

typedef struct
{
    DrivePhase_t phase;
    uint32_t brake_started;
    uint32_t power_since;
    bool power_on;
} DriveState_t;

enum
{
    DRIVE_OK,
    DRIVE_REMOTE_LOST,
    DRIVE_FEEDBACK_LOST,
    DRIVE_TX_FAILED,
    DRIVE_CONTROL_LATE,
    DRIVE_WATCHDOG_FAILED
};

typedef struct
{
    bool initialized;
    uint16_t prev_raw;
    float pos_meas_rad;
    float pos_des_rad;
    float prev_output;
} WheelMitState_t;

static const WheelConfig_t s_wheels[WHEEL_COUNT] = CHASSIS_WHEEL_MAP;
static pid_t s_wheel_pid[WHEEL_COUNT];
static WheelMitState_t s_wheel_mit[WHEEL_COUNT];
static pid_t s_pitch_pid;
static float s_wheel_target[WHEEL_COUNT];
static float s_prev_wheel_meas[WHEEL_COUNT];
static float s_wheel_target_accel[WHEEL_COUNT];
static int16_t s_wheel_cmd_current[WHEEL_COUNT];
static float s_cmd_fwd_rpm;
static float s_cmd_left_rpm;
static float s_last_speed_scale = 1.0f;
static float s_pitch_target_rad;
static uint8_t s_robot_mode;
static DebugTuneParams_t s_tune;

#define CHASSIS_DELAY_RING_LEN 64U
#define CHASSIS_DELAY_RING_MASK (CHASSIS_DELAY_RING_LEN - 1U)

static struct
{
    bool heading_locked;
    float yaw_ref_rad;
    float ch_yaw_rad;
    float omega_ch_rads;
    float last_err_deg;
    float last_corr_rpm;
} s_ch_lqr;

static struct
{
    bool initialized;
    uint8_t idx;
    float wheel_omega_lpf;
    float slip_omega_lpf;
    float ring_orel[CHASSIS_DELAY_RING_LEN];
    float ring_yhead[CHASSIS_DELAY_RING_LEN];
    float ring_owheel[CHASSIS_DELAY_RING_LEN];
} s_ch_est;

typedef enum
{
    AUTO_IDLE = 0,
    AUTO_POWER_SETTLE,
    AUTO_SPINUP,
    AUTO_LEG_1,
    AUTO_BRAKE_MID,
    AUTO_LEG_2,
    AUTO_BRAKE_END
} AutoPhase_t;

static struct
{
    AutoPhase_t phase;
    DebugManeuverCmd_t cmd;
    uint32_t phase_since;
    float locked_world_yaw_rad;
} s_auto;

static struct
{
    float forward_mps;
    float right_mps;
    float x_m;
    float y_m;
    float distance_m;
} s_odom;

typedef enum
{
    V2_STATE_DISARMED = 0,
    V2_STATE_ARMED_STOP,
    V2_STATE_HOLD,
    V2_STATE_PATROL,
    V2_STATE_FAULT_STOP,
    V2_STATE_ESTOP
} V2State_t;

static struct
{
    V2State_t state;
    uint8_t active_mode;
    bool chassis_spin_active;
    bool hold_yaw_latched;
    float hold_yaw_rad;
    uint16_t faults;
    uint32_t armed_motion_cnt;
    uint32_t fault_stop_cnt;
    uint32_t last_seen_stop_cnt;
    bool cmd_timeout_latched;
} s_v2;

static uint32_t get_time_us(void)
{
    uint32_t ms1;
    uint32_t ms2;
    uint32_t us;

    do
    {
        ms1 = HAL_GetTick();
        us = TIM6->CNT;
        ms2 = HAL_GetTick();
    } while (ms1 != ms2);
    return ms1 * 1000U + us;
}

static DebugWireFrameV4_t s_debug_frame;

static void apply_tune_to_pids(void)
{
    uint8_t i;
    const float i_lim = 0.45f * s_tune.wheel_max_current;
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        s_wheel_pid[i].kp = s_tune.wheel_kp;
        s_wheel_pid[i].ki = s_tune.wheel_ki;
        s_wheel_pid[i].kd = s_tune.wheel_kd;
        s_wheel_pid[i].out_limit = s_tune.wheel_max_current;
        s_wheel_pid[i].integ_limit = i_lim;
    }
}

static void load_default_tune_params(void)
{
    s_tune.wheel_kp = CHASSIS_WHEEL_KP;
    s_tune.wheel_ki = CHASSIS_WHEEL_KI;
    s_tune.wheel_kd = CHASSIS_WHEEL_KD;
    s_tune.wheel_ff_current = CHASSIS_WHEEL_FEEDFORWARD_CURRENT;
    s_tune.wheel_max_current = CHASSIS_MAX_CURRENT;
    s_tune.imu_yaw_kp = CHASSIS_IMU_YAW_KP;
    s_tune.imu_yaw_ki = CHASSIS_IMU_YAW_KI;
    s_tune.imu_yaw_kd = CHASSIS_IMU_YAW_GYRO_KD;
    s_tune.lqr_yaw_kp = CHASSIS_LQR_YAW_KP_RPM_PER_RAD;
    s_tune.lqr_omega_kd = CHASSIS_LQR_OMEGA_KD_RPM_PER_RADS;
    s_tune.spintop_lead_s = CHASSIS_SPINTOP_PHASE_LEAD_S;
    s_tune.max_wheel_rpm = CHASSIS_MAX_ROTOR_RPM;
    s_tune.max_translate_rpm = CHASSIS_MAX_TRANSLATE_ROTOR_RPM;
    s_tune.spintop_base_rpm = CHASSIS_SPINTOP_ROTOR_RPM;
    s_tune.spintop_target_rads = CHASSIS_SPINTOP_TARGET_RAD_S;
    s_tune.wheel_mit_kp = CHASSIS_WHEEL_MIT_KP;
    s_tune.wheel_mit_kd = CHASSIS_WHEEL_MIT_KD;
    s_tune.yaw_mit_kp = CHASSIS_IMU_YAW_MIT_KP;
    s_tune.yaw_mit_kd = CHASSIS_IMU_YAW_MIT_KD;
    apply_tune_to_pids();
}

/* Retained for external SWD diagnostics compatibility (board_trace.py). */
volatile uint8_t dbg_chassis_stop_reason;

static bool hardware_mapping_valid(uint8_t mode_switch, uint16_t yaw_id,
                                   uint32_t yaw_forward, int8_t yaw_sign)
{
    uint8_t seen = 0U;
    uint8_t i;

    if ((mode_switch != 1U && mode_switch != 2U) ||
        (yaw_id >= 0x200U && yaw_id <= 0x204U) || yaw_id >= 0x7FFU ||
        yaw_forward > UINT16_MAX ||
        (yaw_sign != -1 && yaw_sign != 1))
    {
        return false;
    }
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        const WheelConfig_t *wheel = &s_wheels[i];
        uint8_t bit;

        if (wheel->node < 1U || wheel->node > 4U ||
            fabsf(wheel->forward) > 1.0f || fabsf(wheel->left) > 1.0f ||
            fabsf(wheel->turn) > 1.0f ||
            (wheel->forward == 0.0f && wheel->left == 0.0f) || wheel->turn == 0.0f)
        {
            return false;
        }
        bit = (uint8_t)(1U << (wheel->node - 1U));
        if ((seen & bit) != 0U)
        {
            return false;
        }
        seen |= bit;
    }
    return true;
}

static float stick_axis(int16_t raw)
{
    if (raw > CHASSIS_STICK_DEADZONE)
    {
        return (float)(raw - CHASSIS_STICK_DEADZONE) /
               (CHASSIS_REMOTE_STICK_MAX - CHASSIS_STICK_DEADZONE);
    }
    if (raw < -CHASSIS_STICK_DEADZONE)
    {
        return (float)(raw + CHASSIS_STICK_DEADZONE) /
               (CHASSIS_REMOTE_STICK_MAX - CHASSIS_STICK_DEADZONE);
    }
    return 0.0f;
}

static uint16_t read_be16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8U) | data[1]);
}

static float wrap_pi(float angle)
{
    while (angle > PI_F)
    {
        angle -= TWO_PI_F;
    }
    while (angle < -PI_F)
    {
        angle += TWO_PI_F;
    }
    return angle;
}

static void stop_pitch_motor(void)
{
    PID_Reset(&s_pitch_pid);
    dbg_vision.pitch_cmd_out = 0;
    (void)PitchMotor_SendCommand(0, 1U);
}

#if CAMERA_YAW_ACTIVE
#define CAMERA_YAW_COMMAND_MS 10U
#define IMU_YAW_COMMAND_MS 2U
#define CAMERA_YAW_ENABLE_TIMEOUT_MS 200U

typedef enum
{
    CAMERA_YAW_OFF,
    CAMERA_YAW_PREPARED,
    CAMERA_YAW_STARTING,
    CAMERA_YAW_HOLDING,
    CAMERA_YAW_STOPPING
} CameraYawPhase_t;

static struct
{
    CameraYawPhase_t phase;
    uint32_t last_tx;
    bool disable_queued;
} s_camera_yaw;

static struct
{
    bool active;
    float yaw_target_rad;
    float integ;
    float chassis_omega_est;
    float gyro_z_lpf;
    float vel_cmd_lpf;
    float tau_ff_lpf;
    float world_rate_cmd;
    float omega_rel_cmd;
    float stick_lpf;
    uint8_t ring_idx;
    float ring_target[CHASSIS_DELAY_RING_LEN];
    float ring_stick[CHASSIS_DELAY_RING_LEN];
} s_imu_yaw;

static void reset_imu_yaw(void)
{
    s_imu_yaw.active = false;
    s_imu_yaw.integ = 0.0f;
    s_imu_yaw.chassis_omega_est = 0.0f;
    s_imu_yaw.gyro_z_lpf = 0.0f;
    s_imu_yaw.vel_cmd_lpf = 0.0f;
    s_imu_yaw.tau_ff_lpf = 0.0f;
    s_imu_yaw.world_rate_cmd = 0.0f;
    s_imu_yaw.omega_rel_cmd = 0.0f;
    s_imu_yaw.stick_lpf = 0.0f;
    s_imu_yaw.ring_idx = 0U;
}

static void stop_camera_yaw(uint32_t now)
{
    ChassisYawFeedback_t yaw;
    const bool feedback_ok = ChassisLink_GetYaw(&yaw) != 0U;

    if (s_camera_yaw.phase == CAMERA_YAW_OFF && feedback_ok && yaw.status == 0U)
    {
        return;
    }
    if (s_camera_yaw.phase != CAMERA_YAW_STOPPING)
    {
        s_camera_yaw.phase = CAMERA_YAW_STOPPING;
        s_camera_yaw.disable_queued = false;
    }
    else if (s_camera_yaw.disable_queued && feedback_ok && yaw.status == 0U)
    {
        s_camera_yaw.phase = CAMERA_YAW_OFF;
        return;
    }
    else if (now - s_camera_yaw.last_tx < CAMERA_YAW_COMMAND_MS)
    {
        return;
    }

    s_camera_yaw.last_tx = now;
    s_camera_yaw.disable_queued = ChassisLink_SetCameraYawEnabled(0U) != 0U;
}

/* Unified 360-degree unlimited MIT velocity controller (kp = 0) with IMU stabilization.
   Used in CL+UP (normal drive), CL+MID (spintop), and OFF (vision tracking) so switching
   modes never causes position-clamp jumps and Big Yaw can rotate 360 deg freely. */
static bool ensure_yaw_velocity_mode(uint32_t now, const ChassisYawFeedback_t *yaw)
{
    if (s_camera_yaw.phase == CAMERA_YAW_STOPPING)
    {
        stop_camera_yaw(now);
        return false;
    }
    if (yaw->status > 1U)
    {
        reset_imu_yaw();
        stop_camera_yaw(now);
        return false;
    }

    if (s_camera_yaw.phase == CAMERA_YAW_OFF)
    {
        if (yaw->status == 1U)
        {
            s_camera_yaw.phase = CAMERA_YAW_HOLDING;
            return true;
        }
        if (ChassisLink_SendCameraYawVelocity(0.0f, CHASSIS_IMU_YAW_MIT_KD) != 0U)
        {
            s_camera_yaw.last_tx = now;
            s_camera_yaw.phase = CAMERA_YAW_PREPARED;
        }
        return false;
    }
    if (s_camera_yaw.phase == CAMERA_YAW_PREPARED)
    {
        if (yaw->status == 1U)
        {
            s_camera_yaw.phase = CAMERA_YAW_HOLDING;
            return true;
        }
        if (now - s_camera_yaw.last_tx >= CAMERA_YAW_ENABLE_TIMEOUT_MS)
        {
            s_camera_yaw.phase = CAMERA_YAW_OFF;
        }
        else if (now - s_camera_yaw.last_tx >= CAMERA_YAW_COMMAND_MS &&
                 ChassisLink_SetCameraYawEnabled(1U) != 0U)
        {
            s_camera_yaw.last_tx = now;
            s_camera_yaw.phase = CAMERA_YAW_STARTING;
        }
        return false;
    }
    if (s_camera_yaw.phase == CAMERA_YAW_STARTING)
    {
        if (yaw->status == 1U)
        {
            s_camera_yaw.phase = CAMERA_YAW_HOLDING;
            return true;
        }
        if (now - s_camera_yaw.last_tx >= CAMERA_YAW_ENABLE_TIMEOUT_MS)
        {
            stop_camera_yaw(now);
        }
        return false;
    }
    if (yaw->status != 1U)
    {
        reset_imu_yaw();
        s_camera_yaw.phase = CAMERA_YAW_OFF;
        return false;
    }
    return true;
}

static void imu_yaw_cycle(uint32_t now, float world_yaw_rad, float world_gyro_z_rads,
                          float omega_stick_rads, bool use_external_target,
                          float external_target_rad, float max_world_rate_rads)
{
    ChassisYawFeedback_t yaw;
    float ref_for_imu_yaw;
    float stick_d58;
    float err_yaw;
    float err_clamped;
    float next_i;
    float world_rate_cmd;
    float omega_rel_cmd;
    float motor_vel_cmd;
    float raw_tau_ff;

    if (ChassisLink_GetYaw(&yaw) == 0U || ChassisLink_CameraYawReady(now) == 0U)
    {
        reset_imu_yaw();
        return;
    }
    if (!ensure_yaw_velocity_mode(now, &yaw))
    {
        return;
    }

    if (!s_imu_yaw.active)
    {
        uint8_t k;
        const float init_yaw = use_external_target ? external_target_rad : world_yaw_rad;

        s_imu_yaw.active = true;
        s_imu_yaw.yaw_target_rad = init_yaw;
        s_imu_yaw.integ = 0.0f;
        s_imu_yaw.chassis_omega_est = s_ch_lqr.omega_ch_rads;
        s_imu_yaw.gyro_z_lpf = world_gyro_z_rads;
        s_imu_yaw.vel_cmd_lpf = 0.0f;
        s_imu_yaw.tau_ff_lpf = 0.0f;
        s_imu_yaw.stick_lpf = 0.0f;
        s_imu_yaw.ring_idx = 0U;
        for (k = 0U; k < CHASSIS_DELAY_RING_LEN; ++k)
        {
            s_imu_yaw.ring_target[k] = init_yaw;
            s_imu_yaw.ring_stick[k] = 0.0f;
        }
    }

    /* Delay-matched chassis angular velocity from 1 kHz 4-wheel kinematics + aligned slip LPF:
       100% decoupled from Gimbal Big Yaw motion so panning never feeds back into itself! */
    s_imu_yaw.chassis_omega_est = s_ch_lqr.omega_ch_rads;
    s_imu_yaw.gyro_z_lpf = world_gyro_z_rads;

    if (use_external_target)
    {
        s_imu_yaw.stick_lpf = 0.0f;
        s_imu_yaw.yaw_target_rad = external_target_rad;
        ref_for_imu_yaw = external_target_rad;
        stick_d58 = 0.0f;
        s_imu_yaw.ring_target[s_imu_yaw.ring_idx] = external_target_rad;
        s_imu_yaw.ring_stick[s_imu_yaw.ring_idx] = 0.0f;
        s_imu_yaw.ring_idx = (uint8_t)((s_imu_yaw.ring_idx + 1U) & CHASSIS_DELAY_RING_MASK);
    }
    else
    {
        const uint8_t idx_y = (uint8_t)((s_imu_yaw.ring_idx - CHASSIS_IMU_YAW_DELAY_MS) &
                                        CHASSIS_DELAY_RING_MASK);
        const uint8_t idx_g = (uint8_t)((s_imu_yaw.ring_idx - CHASSIS_IMU_GYRO_DELAY_MS) &
                                        CHASSIS_DELAY_RING_MASK);

        /* 8 ms LPF on DBUS 70 Hz stick input (zero feedback phase lag!) */
        s_imu_yaw.stick_lpf +=
            (CONTROL_DT / (0.008f + CONTROL_DT)) *
            (omega_stick_rads - s_imu_yaw.stick_lpf);
        s_imu_yaw.yaw_target_rad = wrap_pi(s_imu_yaw.yaw_target_rad +
                                           s_imu_yaw.stick_lpf * CONTROL_DT);

        /* Compare 50ms-delayed target with 50ms-delayed HI91 IMU yaw (Smith-style reference match) */
        ref_for_imu_yaw = s_imu_yaw.ring_target[idx_y];
        stick_d58 = s_imu_yaw.ring_stick[idx_g];

        s_imu_yaw.ring_target[s_imu_yaw.ring_idx] = s_imu_yaw.yaw_target_rad;
        s_imu_yaw.ring_stick[s_imu_yaw.ring_idx] = s_imu_yaw.stick_lpf;
        s_imu_yaw.ring_idx = (uint8_t)((s_imu_yaw.ring_idx + 1U) & CHASSIS_DELAY_RING_MASK);
    }

    err_yaw = wrap_pi(ref_for_imu_yaw - world_yaw_rad);
    err_clamped = fminf(fmaxf(err_yaw, -0.45f), 0.45f);

    if (!use_external_target && fabsf(s_imu_yaw.stick_lpf) > 0.05f)
    {
        /* Gently bleed integrator while actively panning so stick turns never wind up integ */
        next_i = s_imu_yaw.integ * (1.0f - 2.0f * CONTROL_DT);
    }
    else if (fabsf(err_yaw) > 0.002f)
    {
        next_i = s_imu_yaw.integ + s_tune.imu_yaw_ki * err_clamped * CONTROL_DT;
    }
    else
    {
        next_i = s_imu_yaw.integ;
    }
    if (next_i > CHASSIS_IMU_YAW_I_LIMIT)
    {
        next_i = CHASSIS_IMU_YAW_I_LIMIT;
    }
    else if (next_i < -CHASSIS_IMU_YAW_I_LIMIT)
    {
        next_i = -CHASSIS_IMU_YAW_I_LIMIT;
    }

    world_rate_cmd = s_imu_yaw.stick_lpf + s_tune.imu_yaw_kp * err_clamped + next_i -
                     s_tune.imu_yaw_kd * (world_gyro_z_rads - stick_d58);
    if (max_world_rate_rads > 0.0f)
    {
        if (world_rate_cmd > max_world_rate_rads)
        {
            world_rate_cmd = max_world_rate_rads;
        }
        else if (world_rate_cmd < -max_world_rate_rads)
        {
            world_rate_cmd = -max_world_rate_rads;
        }
    }

    omega_rel_cmd = -s_imu_yaw.chassis_omega_est + world_rate_cmd;
    if ((omega_rel_cmd <= CHASSIS_IMU_YAW_MAX_RAD_S || next_i <= s_imu_yaw.integ) &&
        (omega_rel_cmd >= -CHASSIS_IMU_YAW_MAX_RAD_S || next_i >= s_imu_yaw.integ))
    {
        s_imu_yaw.integ = next_i;
    }
    if (omega_rel_cmd > CHASSIS_IMU_YAW_MAX_RAD_S)
    {
        omega_rel_cmd = CHASSIS_IMU_YAW_MAX_RAD_S;
    }
    else if (omega_rel_cmd < -CHASSIS_IMU_YAW_MAX_RAD_S)
    {
        omega_rel_cmd = -CHASSIS_IMU_YAW_MAX_RAD_S;
    }
    s_imu_yaw.world_rate_cmd = world_rate_cmd;
    s_imu_yaw.omega_rel_cmd = omega_rel_cmd;

    /* Direct zero-lag shaft velocity + smooth continuous slip-ring Coulomb assist into 20 kHz FOC */
    motor_vel_cmd = (float)CHASSIS_YAW_SIGN * omega_rel_cmd;
    raw_tau_ff = CHASSIS_IMU_YAW_FF_DRAG_NM *
                 (motor_vel_cmd / sqrtf(motor_vel_cmd * motor_vel_cmd + 0.12f));
    raw_tau_ff = fminf(fmaxf(raw_tau_ff, -CHASSIS_IMU_YAW_MAX_TORQUE_NM),
                       CHASSIS_IMU_YAW_MAX_TORQUE_NM);
    s_imu_yaw.vel_cmd_lpf = motor_vel_cmd;
    s_imu_yaw.tau_ff_lpf = raw_tau_ff;

    if (now - s_camera_yaw.last_tx < IMU_YAW_COMMAND_MS)
    {
        return;
    }
    if (ChassisLink_SendCameraYawMit(0.0f, motor_vel_cmd,
                                     0.0f, s_tune.yaw_mit_kd, raw_tau_ff) != 0U)
    {
        s_camera_yaw.last_tx = now;
        dbg_vision.yaw_target_raw = yaw.position_raw;
    }
}

/* Open-loop chassis-relative CH1 pan fallback used in CL+UP only if IMU is offline. */
static void fallback_yaw_cycle(uint32_t now, float omega_stick_rads)
{
    ChassisYawFeedback_t yaw;
    float motor_vel_cmd;

    if (ChassisLink_GetYaw(&yaw) == 0U || ChassisLink_CameraYawReady(now) == 0U)
    {
        return;
    }
    if (!ensure_yaw_velocity_mode(now, &yaw))
    {
        return;
    }
    if (now - s_camera_yaw.last_tx < IMU_YAW_COMMAND_MS)
    {
        return;
    }
    motor_vel_cmd = (float)CHASSIS_YAW_SIGN * omega_stick_rads;
    if (ChassisLink_SendCameraYawVelocity(motor_vel_cmd, s_tune.yaw_mit_kd) != 0U)
    {
        s_camera_yaw.last_tx = now;
        dbg_vision.yaw_target_raw = yaw.position_raw;
    }
}
#endif

static void vision_track_cycle(uint32_t now, float world_yaw_rad, float world_gyro_z_rads,
                               float world_pitch_rad, float enc_pitch_rad,
                               bool imu_online, const PitchMotorFeedback_t *pitch_fb,
                               VisionCommand_t cmd)
{
    dbg_vision.rx_online = cmd.online;
    dbg_vision.rx_tracking = cmd.tracking;
    dbg_vision.cmd_yaw_rad = cmd.yaw;
    dbg_vision.cmd_pitch_rad = cmd.pitch;

#if VISION_TRACK_MOTOR_ENABLE
    {
        const bool track_ok = (cmd.online != 0U) && (cmd.tracking != 0U) &&
                              imu_online && (pitch_fb != NULL) && (pitch_fb->online != 0U);
        if (!track_ok)
        {
            dbg_vision.track_active = 0U;
#if CAMERA_YAW_ACTIVE
            reset_imu_yaw();
            stop_camera_yaw(now);
#else
            (void)now;
#endif
            stop_pitch_motor();
            return;
        }
        dbg_vision.track_active = 1U;

#if CAMERA_YAW_ACTIVE
        imu_yaw_cycle(now, world_yaw_rad, world_gyro_z_rads, 0.0f,
                      true, cmd.yaw, VISION_YAW_MAX_SPEED_RAD_S);
        if (!s_imu_yaw.active)
        {
            dbg_vision.track_active = 0U;
            stop_pitch_motor();
            return;
        }
#else
        (void)now;
        (void)world_yaw_rad;
        (void)world_gyro_z_rads;
#endif

        {
            const float target_pitch = fminf(fmaxf(cmd.pitch, VISION_PITCH_MIN_RAD), VISION_PITCH_MAX_RAD);
            const float err_rad = target_pitch - world_pitch_rad;
            const float dir_sign = VISION_PITCH_MOTOR_SIGN * VISION_PITCH_ENC_SIGN;
            float err_counts = dir_sign * (err_rad * COUNTS_PER_RAD_F);
            const float measured_rate = VISION_PITCH_MOTOR_SIGN *
                                        ((float)pitch_fb->speed_rpm * (8192.0f / 60.0f));
            const float gravity_ff = dir_sign * VISION_PITCH_GRAVITY_FF * cosf(world_pitch_rad);
            float out;

            s_pitch_target_rad = target_pitch;

            if (fabsf(err_counts) < VISION_PITCH_DEADBAND_COUNTS)
            {
                err_counts = 0.0f;
            }
            out = PID_UpdateWithFeedforward(&s_pitch_pid, err_counts, measured_rate, CONTROL_DT,
                                            gravity_ff, VISION_PITCH_SLEW_PER_S,
                                            VISION_PITCH_SLEW_PER_S);

            /* Prevent driving further past soft mechanical limits. */
            if (((world_pitch_rad >= VISION_PITCH_MAX_RAD || enc_pitch_rad >= VISION_PITCH_MAX_RAD) &&
                 (out * dir_sign) > 0.0f) ||
                ((world_pitch_rad <= VISION_PITCH_MIN_RAD || enc_pitch_rad <= VISION_PITCH_MIN_RAD) &&
                 (out * dir_sign) < 0.0f))
            {
                out = 0.0f;
                PID_Reset(&s_pitch_pid);
            }
            dbg_vision.pitch_cmd_out = (int16_t)out;
            (void)PitchMotor_SendCommand((int16_t)out, 0U);
        }
    }
#else
    (void)now;
    (void)world_yaw_rad;
    (void)world_gyro_z_rads;
    (void)world_pitch_rad;
    (void)enc_pitch_rad;
    (void)imu_online;
    (void)pitch_fb;
    dbg_vision.track_active = 0U;
#if CAMERA_YAW_ACTIVE
    reset_imu_yaw();
    stop_camera_yaw(now);
#endif
    stop_pitch_motor();
#endif
}

static bool motor_feedback(uint16_t id, uint32_t now, ChassisCanFrame_t *frame)
{
    return ChassisLink_FindCanNode(id, frame) != 0U && frame->len == 8U &&
           now - frame->last_tick < CHASSIS_CAN_TIMEOUT_MS &&
           read_be16(frame->data) < ENCODER_COUNTS;
}

static struct
{
    uint16_t raw_prev;
    float heading_rad;
    bool initialized;
} s_yaw_heading;

static void update_yaw_heading(const ChassisYawFeedback_t *yaw)
{
    if (!s_yaw_heading.initialized)
    {
        const int32_t base_counts = (int32_t)yaw->position_raw - (int32_t)CHASSIS_YAW_FORWARD_RAW;
        s_yaw_heading.raw_prev = yaw->position_raw;
        s_yaw_heading.heading_rad = wrap_pi((float)(base_counts * CHASSIS_YAW_SIGN) *
                                            DM_POSITION_RADIANS_PER_COUNT);
        s_yaw_heading.initialized = true;
        return;
    }

    if ((yaw->position_raw == 0U || yaw->position_raw == 65535U) &&
        s_yaw_heading.raw_prev == yaw->position_raw)
    {
        /* Damiao clamps position_raw beyond +/-PMAX: integrate shaft velocity with deadband. */
        if (fabsf(yaw->velocity_rads) > 0.03f)
        {
            s_yaw_heading.heading_rad = wrap_pi(
                s_yaw_heading.heading_rad +
                (float)CHASSIS_YAW_SIGN * yaw->velocity_rads * CONTROL_DT);
        }
    }
    else if (yaw->position_raw != s_yaw_heading.raw_prev)
    {
        int32_t diff_counts = (int32_t)yaw->position_raw - (int32_t)s_yaw_heading.raw_prev;
        if (diff_counts > 32768)
        {
            diff_counts -= 65535;
        }
        else if (diff_counts < -32768)
        {
            diff_counts += 65535;
        }
        s_yaw_heading.heading_rad = wrap_pi(
            s_yaw_heading.heading_rad +
            (float)(diff_counts * CHASSIS_YAW_SIGN) * DM_POSITION_RADIANS_PER_COUNT);
        s_yaw_heading.raw_prev = yaw->position_raw;
    }
}

static bool chassis_feedback(float *heading, int16_t speed[WHEEL_COUNT],
                             uint16_t rotor_angle[WHEEL_COUNT])
{
    ChassisCanFrame_t frame;
    ChassisYawFeedback_t yaw;
    const uint32_t now = HAL_GetTick();
    uint8_t i;

    if (ChassisLink_CanBusOff() != 0U ||
        ChassisLink_GetYaw(&yaw) == 0U || yaw.status > 1U)
    {
        return false;
    }
    if (!s_yaw_heading.initialized)
    {
        update_yaw_heading(&yaw);
    }
    *heading = s_yaw_heading.heading_rad;

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        if (!motor_feedback(C620_FEEDBACK_BASE + s_wheels[i].node, now, &frame))
        {
            return false;
        }
        rotor_angle[i] = read_be16(&frame.data[0]);
        speed[i] = (int16_t)read_be16(&frame.data[2]);
    }
    return true;
}

/* 1 kHz delay-matched chassis yaw & angular-rate estimator:
   Fuses 4-wheel Mecanum turn kinematics (<2 ms lag, zero Gimbal coupling) with
   time-aligned (HI91 IMU - delayed Damiao) slip observer so Gimbal panning NEVER
   hallucinates fake chassis spin in Normal or Spintop modes. */
static void update_chassis_state_estimate(uint32_t now, bool imu_online, bool yaw_online,
                                          const ChassisYawFeedback_t *yaw_fb,
                                          float world_yaw_rad, float world_gyro_z_rads)
{
    ChassisCanFrame_t frame;
    float sum_turn_rpm = 0.0f;
    uint8_t wheels_ok = 0U;
    float wheel_omega_raw = 0.0f;
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        if (motor_feedback(C620_FEEDBACK_BASE + s_wheels[i].node, now, &frame))
        {
            const int16_t r_rpm = (int16_t)read_be16(&frame.data[2]);
            sum_turn_rpm += s_wheels[i].turn * (float)r_rpm;
            ++wheels_ok;
        }
    }
    if (wheels_ok == WHEEL_COUNT)
    {
        wheel_omega_raw = (0.25f * sum_turn_rpm) * CHASSIS_WHEEL_TURN_RADS_PER_RPM;
    }
    s_ch_est.wheel_omega_lpf +=
        (CONTROL_DT / (0.008f + CONTROL_DT)) *
        (wheel_omega_raw - s_ch_est.wheel_omega_lpf);

    if (imu_online && yaw_online && s_yaw_heading.initialized)
    {
        const float omega_rel_left = (float)CHASSIS_YAW_SIGN * yaw_fb->velocity_rads;
        uint8_t idx_g;
        uint8_t idx_y;
        float imu_ch_d;
        float slip_meas;

        if (!s_ch_est.initialized)
        {
            uint8_t k;
            for (k = 0U; k < CHASSIS_DELAY_RING_LEN; ++k)
            {
                s_ch_est.ring_orel[k] = omega_rel_left;
                s_ch_est.ring_yhead[k] = s_yaw_heading.heading_rad;
                s_ch_est.ring_owheel[k] = s_ch_est.wheel_omega_lpf;
            }
            s_ch_est.idx = 0U;
            s_ch_est.slip_omega_lpf = 0.0f;
            s_ch_est.initialized = true;
        }

        idx_g = (uint8_t)((s_ch_est.idx - CHASSIS_IMU_GYRO_DELAY_MS) & CHASSIS_DELAY_RING_MASK);
        idx_y = (uint8_t)((s_ch_est.idx - CHASSIS_IMU_YAW_DELAY_MS) & CHASSIS_DELAY_RING_MASK);

        s_ch_lqr.ch_yaw_rad = wrap_pi(world_yaw_rad - s_ch_est.ring_yhead[idx_y]);
        imu_ch_d = world_gyro_z_rads - s_ch_est.ring_orel[idx_g];
        slip_meas = imu_ch_d - s_ch_est.ring_owheel[idx_g];
        s_ch_est.slip_omega_lpf +=
            (CONTROL_DT / (CHASSIS_IMU_YAW_SLIP_TAU_S + CONTROL_DT)) *
            (slip_meas - s_ch_est.slip_omega_lpf);
        s_ch_lqr.omega_ch_rads = s_ch_est.wheel_omega_lpf + s_ch_est.slip_omega_lpf;

        s_ch_est.ring_orel[s_ch_est.idx] = omega_rel_left;
        s_ch_est.ring_yhead[s_ch_est.idx] = s_yaw_heading.heading_rad;
        s_ch_est.ring_owheel[s_ch_est.idx] = s_ch_est.wheel_omega_lpf;
        s_ch_est.idx = (uint8_t)((s_ch_est.idx + 1U) & CHASSIS_DELAY_RING_MASK);
    }
    else
    {
        s_ch_est.initialized = false;
        s_ch_est.slip_omega_lpf = 0.0f;
        s_ch_lqr.omega_ch_rads = s_ch_est.wheel_omega_lpf;
    }
}

static void wheel_mit_update_angle(WheelMitState_t *mit, uint16_t raw_angle)
{
    if (!mit->initialized)
    {
        mit->prev_raw = raw_angle;
        mit->pos_meas_rad = 0.0f;
        mit->pos_des_rad = 0.0f;
        mit->prev_output = 0.0f;
        mit->initialized = true;
    }
    else
    {
        int32_t diff = (int32_t)raw_angle - (int32_t)mit->prev_raw;
        if (diff > 4096)
        {
            diff -= 8192;
        }
        else if (diff < -4096)
        {
            diff += 8192;
        }
        mit->pos_meas_rad += (float)diff * ROTOR_RAD_PER_COUNT;
        mit->prev_raw = raw_angle;
        if (fabsf(mit->pos_meas_rad) > 1000.0f)
        {
            const float shift = mit->pos_meas_rad;
            mit->pos_meas_rad -= shift;
            mit->pos_des_rad -= shift;
        }
    }
}

static void wheel_mit_reset_phase(void)
{
    uint8_t i;
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        s_wheel_mit[i].pos_des_rad = s_wheel_mit[i].pos_meas_rad;
        s_wheel_mit[i].prev_output = 0.0f;
    }
}

static float slew_toward(float current, float desired, float max_delta)
{
    if (desired > current + max_delta)
    {
        return current + max_delta;
    }
    if (desired < current - max_delta)
    {
        return current - max_delta;
    }
    return desired;
}

static void mix_wheels_lqr(float heading_eff, float fwd_rpm, float left_rpm, float turn_rpm,
                           float target[WHEEL_COUNT])
{
    const float c = cosf(heading_eff);
    const float s = sinf(heading_eff);
    const float x = c * fwd_rpm - s * left_rpm;
    const float y = s * fwd_rpm + c * left_rpm;
    const float max_rpm = s_tune.max_wheel_rpm;
    float peak = max_rpm;
    float scale;
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        const WheelConfig_t *wheel = &s_wheels[i];
        const float mixed = wheel->forward * x + wheel->left * y + wheel->turn * turn_rpm;
        target[i] = mixed;
        if (fabsf(mixed) > peak)
        {
            peak = fabsf(mixed);
        }
    }
    scale = max_rpm / peak;
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        target[i] *= scale;
    }
    s_last_speed_scale = scale;
}

static void stop_wheels(void)
{
    static const uint8_t zero_current[8] = {0};
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        PID_Reset(&s_wheel_pid[i]);
        s_wheel_mit[i].initialized = false;
        s_wheel_mit[i].pos_meas_rad = 0.0f;
        s_wheel_mit[i].pos_des_rad = 0.0f;
        s_wheel_mit[i].prev_output = 0.0f;
        s_wheel_target[i] = 0.0f;
        s_wheel_target_accel[i] = 0.0f;
        s_wheel_cmd_current[i] = 0;
    }
    s_cmd_fwd_rpm = 0.0f;
    s_cmd_left_rpm = 0.0f;
    s_ch_lqr.heading_locked = false;
    s_ch_lqr.last_err_deg = 0.0f;
    s_ch_lqr.last_corr_rpm = 0.0f;
    s_last_speed_scale = 1.0f;
    (void)ChassisLink_SendWheels(zero_current, 1U);
}

static void stop_gimbal(uint32_t now)
{
#if CAMERA_YAW_ACTIVE
    reset_imu_yaw();
    stop_camera_yaw(now);
#else
    (void)now;
#endif
    stop_pitch_motor();
    dbg_vision.track_active = 0U;
}

static void stop_all_motion(uint32_t now)
{
    stop_gimbal(now);
    stop_wheels();
}

static void pack_current(uint8_t current[8], uint8_t node, float output)
{
    const uint8_t slot = 2U * (node - 1U);
    const uint16_t command = (uint16_t)(int16_t)output;
    current[slot] = (uint8_t)(command >> 8U);
    current[slot + 1U] = (uint8_t)command;
}

static void drive_wheels_lqr(float heading, float forward_norm, float left_norm,
                             float turn_norm, bool spintop_mode, float custom_spin_rads,
                             bool lqr_heading_ok,
                             const int16_t speed[WHEEL_COUNT],
                             const uint16_t rotor_angle[WHEEL_COUNT])
{
    uint8_t current[8];
    float desired[WHEEL_COUNT];
    const float cmd_step = CHASSIS_CMD_ACCEL_RPM_PER_S * CONTROL_DT;
    const float wheel_max_step = CHASSIS_WHEEL_TARGET_SLEW_RPM_PER_S * CONTROL_DT;
    float heading_eff = heading;
    float turn_rpm = 0.0f;
    uint8_t i;

    /* Layer 3 (Top) — Whole-Chassis LQR State Feedback & Rotational Phase-Lead Kinematics */
    s_cmd_fwd_rpm = slew_toward(s_cmd_fwd_rpm, forward_norm * s_tune.max_translate_rpm, cmd_step);
    s_cmd_left_rpm = slew_toward(s_cmd_left_rpm, left_norm * s_tune.max_translate_rpm, cmd_step);

    if (spintop_mode)
    {
        const float max_spin = 0.90f * s_tune.max_wheel_rpm;
        float err_omega;
        float spin_cmd;

        if (fabsf(custom_spin_rads) > 0.0001f)
        {
            /* V2 independent signed chassis angular-rate closed loop */
            const float ff_rpm = custom_spin_rads / CHASSIS_WHEEL_TURN_RADS_PER_RPM;
            err_omega = custom_spin_rads - s_ch_lqr.omega_ch_rads;
            spin_cmd = ff_rpm + s_tune.lqr_omega_kd * err_omega;
            if (spin_cmd < -max_spin)
            {
                spin_cmd = -max_spin;
            }
            else if (spin_cmd > max_spin)
            {
                spin_cmd = max_spin;
            }
        }
        else
        {
            const float min_spin = 0.35f * s_tune.max_wheel_rpm;
            err_omega = s_tune.spintop_target_rads - s_ch_lqr.omega_ch_rads;
            spin_cmd = s_tune.spintop_base_rpm + s_tune.lqr_omega_kd * err_omega;
            if (spin_cmd < min_spin)
            {
                spin_cmd = min_spin;
            }
            else if (spin_cmd > max_spin)
            {
                spin_cmd = max_spin;
            }
        }
        turn_rpm = spin_cmd;
        s_ch_lqr.heading_locked = false;
        s_ch_lqr.last_err_deg = err_omega * RAD_TO_DEG_F;
        s_ch_lqr.last_corr_rpm = s_tune.lqr_omega_kd * err_omega;
        heading_eff = wrap_pi(heading - s_tune.spintop_lead_s * s_ch_lqr.omega_ch_rads);
    }
    else if (fabsf(turn_norm) > 0.001f)
    {
        turn_rpm = turn_norm * s_tune.max_translate_rpm;
        s_ch_lqr.yaw_ref_rad = s_ch_lqr.ch_yaw_rad;
        s_ch_lqr.heading_locked = false;
        s_ch_lqr.last_err_deg = 0.0f;
        s_ch_lqr.last_corr_rpm = 0.0f;
    }
    else if (lqr_heading_ok && (fabsf(s_cmd_fwd_rpm) > 1.0f || fabsf(s_cmd_left_rpm) > 1.0f))
    {
        float err_yaw;
        float corr;

        if (!s_ch_lqr.heading_locked)
        {
            s_ch_lqr.yaw_ref_rad = s_ch_lqr.ch_yaw_rad;
            s_ch_lqr.heading_locked = true;
        }
        err_yaw = wrap_pi(s_ch_lqr.yaw_ref_rad - s_ch_lqr.ch_yaw_rad);
        corr = s_tune.lqr_yaw_kp * err_yaw - s_tune.lqr_omega_kd * s_ch_lqr.omega_ch_rads;
        if (corr > CHASSIS_LQR_MAX_CORR_RPM)
        {
            corr = CHASSIS_LQR_MAX_CORR_RPM;
        }
        else if (corr < -CHASSIS_LQR_MAX_CORR_RPM)
        {
            corr = -CHASSIS_LQR_MAX_CORR_RPM;
        }
        turn_rpm = corr;
        s_ch_lqr.last_err_deg = err_yaw * RAD_TO_DEG_F;
        s_ch_lqr.last_corr_rpm = corr;
    }
    else
    {
        s_ch_lqr.heading_locked = false;
        s_ch_lqr.last_err_deg = 0.0f;
        s_ch_lqr.last_corr_rpm = 0.0f;
    }

    mix_wheels_lqr(heading_eff, s_cmd_fwd_rpm, s_cmd_left_rpm, turn_rpm, desired);

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        const float measured = (float)speed[i];
        const float prev_target = s_wheel_target[i];
        const float target = slew_toward(prev_target, desired[i], wheel_max_step);
        const float error = target - measured;
        const float raw_target_accel = (target - prev_target) / CONTROL_DT;
        const float meas_accel = (measured - s_prev_wheel_meas[i]) / CONTROL_DT;
        const float smooth_sign = target / sqrtf(target * target +
                                                 CHASSIS_WHEEL_FEEDFORWARD_FULL_RPM *
                                                 CHASSIS_WHEEL_FEEDFORWARD_FULL_RPM);
        const float omega_des_rads = target * RPM_TO_RADS_F;
        const float omega_meas_rads = measured * RPM_TO_RADS_F;
        const float phase_win = spintop_mode ? (0.55f * CHASSIS_WHEEL_MIT_POS_WINDOW_RAD)
                                             : CHASSIS_WHEEL_MIT_POS_WINDOW_RAD;
        const float kp_mit_eff = spintop_mode ? (0.35f * s_tune.wheel_mit_kp)
                                              : s_tune.wheel_mit_kp;
        WheelMitState_t *mit = &s_wheel_mit[i];
        pid_t *pid = &s_wheel_pid[i];
        float pid_trim;
        float model_ff;
        float mit_desired;
        float max_delta;
        float output;

        s_wheel_target[i] = target;
        s_prev_wheel_meas[i] = measured;

        /* 8 ms LPF on target rotor acceleration for inertia torque feedforward. */
        s_wheel_target_accel[i] += (CONTROL_DT / (0.008f + CONTROL_DT)) *
                                   (raw_target_accel - s_wheel_target_accel[i]);

        /* Layer 2 (Middle) — Disturbance-Rejection PID Trim Torque */
        if (!spintop_mode && prev_target * target < 0.0f)
        {
            pid->integ = 0.0f;
            mit->pos_des_rad = mit->pos_meas_rad;
        }
        pid_trim = PID_UpdateWithFeedforward(
            pid, error, meas_accel, CONTROL_DT, 0.0f,
            CHASSIS_WHEEL_CURRENT_RISE_RATE, CHASSIS_WHEEL_CURRENT_RELEASE_RATE);

        /* Layer 1 (Bottom) — 1 kHz M3508 MIT Impedance Controller:
           I_cmd = Kp_mit * (theta_des - theta_meas) + Kd_mit * (omega_des - omega_meas) + I_ff */
        wheel_mit_update_angle(mit, rotor_angle[i]);
        mit->pos_des_rad += omega_des_rads * CONTROL_DT;
        if (mit->pos_des_rad > mit->pos_meas_rad + phase_win)
        {
            mit->pos_des_rad = mit->pos_meas_rad + phase_win;
        }
        else if (mit->pos_des_rad < mit->pos_meas_rad - phase_win)
        {
            mit->pos_des_rad = mit->pos_meas_rad - phase_win;
        }

        model_ff = s_tune.wheel_ff_current * smooth_sign +
                   CHASSIS_WHEEL_MIT_VISCOUS_FF * target +
                   CHASSIS_WHEEL_ACCEL_FF * s_wheel_target_accel[i];

        mit_desired = kp_mit_eff * (mit->pos_des_rad - mit->pos_meas_rad) +
                      s_tune.wheel_mit_kd * (omega_des_rads - omega_meas_rads) +
                      model_ff + pid_trim;

        max_delta = ((mit_desired * mit->prev_output < 0.0f) ||
                     (fabsf(mit_desired) < fabsf(mit->prev_output)))
                        ? (CHASSIS_WHEEL_CURRENT_RELEASE_RATE * CONTROL_DT)
                        : (CHASSIS_WHEEL_CURRENT_RISE_RATE * CONTROL_DT);
        output = slew_toward(mit->prev_output, mit_desired, max_delta);
        if (output > s_tune.wheel_max_current)
        {
            output = s_tune.wheel_max_current;
        }
        else if (output < -s_tune.wheel_max_current)
        {
            output = -s_tune.wheel_max_current;
        }

        if (measured * output > 0.0f && fabsf(measured) > s_tune.max_wheel_rpm)
        {
            const float remaining = s_tune.max_wheel_rpm +
                                    CHASSIS_WHEEL_OVERSPEED_MARGIN_RPM - fabsf(measured);
            const float limit = (remaining > 0.0f) ?
                s_tune.wheel_max_current * remaining / CHASSIS_WHEEL_OVERSPEED_MARGIN_RPM : 0.0f;
            if (fabsf(output) > limit)
            {
                output = (output > 0.0f) ? limit : -limit;
            }
        }
        mit->prev_output = output;
        s_wheel_cmd_current[i] = (int16_t)output;
        pack_current(current, s_wheels[i].node, output);
    }
    (void)ChassisLink_SendWheels(current, 0U);
}

static void brake_wheels(DriveState_t *state, const int16_t speed[WHEEL_COUNT],
                         const uint16_t rotor_angle[WHEEL_COUNT])
{
    uint8_t current[8];
    bool braking = false;
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        const float measured = (float)speed[i];
        const float omega_meas_rads = measured * RPM_TO_RADS_F;
        WheelMitState_t *mit = &s_wheel_mit[i];
        pid_t *pid = &s_wheel_pid[i];

        wheel_mit_update_angle(mit, rotor_angle[i]);
        if (mit->pos_des_rad > mit->pos_meas_rad + 1.0f)
        {
            mit->pos_des_rad = mit->pos_meas_rad + 1.0f;
        }
        else if (mit->pos_des_rad < mit->pos_meas_rad - 1.0f)
        {
            mit->pos_des_rad = mit->pos_meas_rad - 1.0f;
        }

        PID_Reset(pid);
        s_wheel_target[i] = 0.0f;
        if (fabsf(measured) > CHASSIS_BRAKE_END_RPM)
        {
            const float kd_eff = fmaxf(25.0f, s_tune.wheel_mit_kd);
            float cmd = 0.5f * s_tune.wheel_mit_kp * (mit->pos_des_rad - mit->pos_meas_rad) -
                        kd_eff * omega_meas_rads;
            cmd = slew_toward(mit->prev_output, cmd, CHASSIS_BRAKE_CURRENT_RISE_RATE * CONTROL_DT);
            if (cmd > CHASSIS_BRAKE_MAX_CURRENT)
            {
                cmd = CHASSIS_BRAKE_MAX_CURRENT;
            }
            else if (cmd < -CHASSIS_BRAKE_MAX_CURRENT)
            {
                cmd = -CHASSIS_BRAKE_MAX_CURRENT;
            }
            mit->prev_output = cmd;
            s_wheel_cmd_current[i] = (int16_t)cmd;
            pack_current(current, s_wheels[i].node, cmd);
            braking = true;
        }
        else
        {
            mit->pos_des_rad = mit->pos_meas_rad;
            mit->prev_output = 0.0f;
            s_wheel_cmd_current[i] = 0;
            pack_current(current, s_wheels[i].node, 0.0f);
        }
    }
    if (!braking)
    {
        state->phase = DRIVE_READY;
        stop_wheels();
        return;
    }
    (void)ChassisLink_SendWheels(current, 0U);
}

static void run_auto_maneuver(DriveState_t *state, uint32_t now,
                              float world_yaw_rad, float world_gyro_z_rads,
                              bool imu_online, bool lqr_heading_ok)
{
    float heading = 0.0f;
    int16_t speeds[WHEEL_COUNT] = {0};
    uint16_t angles[WHEEL_COUNT] = {0};
    float fwd = 0.0f;
    float left = 0.0f;
    float turn = 0.0f;
    bool spintop = false;
    const uint32_t elapsed = now - s_auto.phase_since;
    const float dist_sq = s_odom.x_m * s_odom.x_m + s_odom.y_m * s_odom.y_m;

    dbg_vision.track_active = 0U;
    stop_pitch_motor();

    if (!state->power_on)
    {
        MotorPower_Enable();
        state->power_on = true;
        state->power_since = now;
        s_auto.phase = AUTO_POWER_SETTLE;
        s_auto.phase_since = now;
        stop_all_motion(now);
        return;
    }

    if (s_auto.phase == AUTO_POWER_SETTLE)
    {
        s_robot_mode = DEBUG_ROBOT_MODE_STANDBY;
        if (elapsed >= 250U && (elapsed >= 450U || fabsf(s_ch_lqr.omega_ch_rads) < 0.12f))
        {
            s_auto.locked_world_yaw_rad = world_yaw_rad;
            s_ch_lqr.yaw_ref_rad = s_ch_lqr.ch_yaw_rad;
            s_ch_lqr.heading_locked = true;
            wheel_mit_reset_phase();
            s_auto.phase = (s_auto.cmd.type == DEBUG_MANEUVER_SPINTOP_ROUNDTRIP)
                               ? AUTO_SPINUP
                               : AUTO_LEG_1;
            s_auto.phase_since = now;
        }
        stop_wheels();
        if (imu_online)
        {
            imu_yaw_cycle(now, world_yaw_rad, world_gyro_z_rads, 0.0f,
                          true, world_yaw_rad, 0.0f);
        }
        return;
    }

    if (!imu_online || !chassis_feedback(&heading, speeds, angles))
    {
        s_auto.phase = AUTO_IDLE;
        stop_all_motion(now);
        return;
    }

#if CAMERA_YAW_ACTIVE
    imu_yaw_cycle(now, world_yaw_rad, world_gyro_z_rads, 0.0f,
                  true, s_auto.locked_world_yaw_rad, 0.0f);
    if (!s_imu_yaw.active)
    {
        stop_wheels();
        return;
    }
#endif

    /* Safety position fence around trial origin */
    if (s_auto.phase != AUTO_BRAKE_END &&
        dist_sq > (s_auto.cmd.fence_m * s_auto.cmd.fence_m))
    {
        s_auto.phase = AUTO_BRAKE_END;
        s_auto.phase_since = now;
    }

    switch (s_auto.phase)
    {
    case AUTO_SPINUP:
        spintop = true;
        if (elapsed >= 350U)
        {
            s_auto.phase = AUTO_LEG_1;
            s_auto.phase_since = now;
        }
        break;

    case AUTO_LEG_1:
        if (s_auto.cmd.type == DEBUG_MANEUVER_STRAIGHT_ROUNDTRIP)
        {
            fwd = s_auto.cmd.vx_norm;
        }
        else if (s_auto.cmd.type == DEBUG_MANEUVER_STRAFE_ROUNDTRIP)
        {
            left = s_auto.cmd.vy_norm;
        }
        else if (s_auto.cmd.type == DEBUG_MANEUVER_TURN_ROUNDTRIP)
        {
            turn = s_auto.cmd.wz_norm;
        }
        else if (s_auto.cmd.type == DEBUG_MANEUVER_SPINTOP_ROUNDTRIP)
        {
            spintop = true;
            fwd = s_auto.cmd.vx_norm;
            left = s_auto.cmd.vy_norm;
        }
        else
        {
            spintop = (s_auto.cmd.spintop != 0U);
            fwd = s_auto.cmd.vx_norm;
            left = s_auto.cmd.vy_norm;
            turn = s_auto.cmd.wz_norm;
        }
        if (elapsed >= s_auto.cmd.leg_ms)
        {
            if (s_auto.cmd.type == DEBUG_MANEUVER_PULSE)
            {
                s_auto.phase = AUTO_BRAKE_END;
            }
            else if (s_auto.cmd.type == DEBUG_MANEUVER_SPINTOP_ROUNDTRIP)
            {
                s_auto.phase = AUTO_LEG_2;
            }
            else
            {
                s_auto.phase = AUTO_BRAKE_MID;
            }
            s_auto.phase_since = now;
        }
        break;

    case AUTO_BRAKE_MID:
        s_robot_mode = DEBUG_ROBOT_MODE_NORMAL_IMU;
        s_cmd_fwd_rpm = 0.0f;
        s_cmd_left_rpm = 0.0f;
        brake_wheels(state, speeds, angles);
        if (elapsed >= 350U || state->phase == DRIVE_READY)
        {
            s_ch_lqr.heading_locked = true;
            wheel_mit_reset_phase();
            s_auto.phase = AUTO_LEG_2;
            s_auto.phase_since = now;
        }
        return;

    case AUTO_LEG_2:
        if (s_auto.cmd.type == DEBUG_MANEUVER_STRAIGHT_ROUNDTRIP)
        {
            fwd = -s_auto.cmd.vx_norm;
        }
        else if (s_auto.cmd.type == DEBUG_MANEUVER_STRAFE_ROUNDTRIP)
        {
            left = -s_auto.cmd.vy_norm;
        }
        else if (s_auto.cmd.type == DEBUG_MANEUVER_TURN_ROUNDTRIP)
        {
            turn = -s_auto.cmd.wz_norm;
        }
        else if (s_auto.cmd.type == DEBUG_MANEUVER_SPINTOP_ROUNDTRIP)
        {
            spintop = true;
            fwd = -s_auto.cmd.vx_norm;
            left = -s_auto.cmd.vy_norm;
        }
        if (elapsed >= s_auto.cmd.leg_ms)
        {
            s_auto.phase = AUTO_BRAKE_END;
            s_auto.phase_since = now;
        }
        break;

    case AUTO_BRAKE_END:
        s_robot_mode = DEBUG_ROBOT_MODE_STANDBY;
        s_cmd_fwd_rpm = 0.0f;
        s_cmd_left_rpm = 0.0f;
        brake_wheels(state, speeds, angles);
        if (elapsed >= 450U || state->phase == DRIVE_READY)
        {
            s_auto.phase = AUTO_IDLE;
            stop_all_motion(now);
        }
        return;

    default:
        s_auto.phase = AUTO_IDLE;
        stop_all_motion(now);
        return;
    }

    s_robot_mode = spintop ? DEBUG_ROBOT_MODE_SPINTOP : DEBUG_ROBOT_MODE_NORMAL_IMU;
    state->phase = DRIVE_ACTIVE;
    drive_wheels_lqr(heading, fwd, left, turn, spintop, 0.0f, lqr_heading_ok, speeds, angles);
}

static uint16_t compute_v2_hw_faults(const ChassisRemote_t *remote, uint8_t mode,
                                     bool imu_online, bool yaw_online,
                                     const ChassisYawFeedback_t *yaw_fb, bool wheels_ok,
                                     bool watchdog_ok)
{
    uint16_t f = 0U;
    uint8_t i;

    if (!imu_online)
    {
        f |= RM_SPIN_FAULT_IMU_OFFLINE;
    }
    if (ChassisLink_CanBusOff() != 0U || !yaw_online || !wheels_ok)
    {
        f |= RM_SPIN_FAULT_CAN_OFFLINE;
    }
    if (remote->online == 0U)
    {
        f |= RM_SPIN_FAULT_RC_OFFLINE;
    }
    if ((remote->online != 0U && mode == VISION_REMOTE_SWITCH_HL) || !watchdog_ok)
    {
        f |= RM_SPIN_FAULT_ESTOP;
    }
    if (!yaw_online || !s_yaw_heading.initialized || (yaw_fb != NULL && yaw_fb->status > 1U))
    {
        f |= RM_SPIN_FAULT_ENCODER_INVALID;
    }
    if (yaw_online && yaw_fb != NULL &&
        (yaw_fb->status > 1U || yaw_fb->mos_temp >= 85U || yaw_fb->coil_temp >= 95U))
    {
        f |= RM_SPIN_FAULT_MOTOR_LIMIT;
    }
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        if (s_debug_frame.motor[i].online != 0U && s_debug_frame.motor[i].temperature >= 85U)
        {
            f |= RM_SPIN_FAULT_MOTOR_LIMIT;
        }
    }
    return f;
}

static void update_v2_state_machine(bool radar_nav_mode, uint16_t hw_faults,
                                    float world_yaw_rad, const SpinNavCommand_t *spin_cmd)
{
    uint16_t faults;

    if ((hw_faults & RM_SPIN_FAULT_ESTOP) != 0U)
    {
        s_v2.state = V2_STATE_ESTOP;
        s_v2.active_mode = RM_SPIN_MODE_STOP;
        s_v2.chassis_spin_active = false;
        s_v2.hold_yaw_latched = false;
        s_v2.cmd_timeout_latched = false;
        s_v2.last_seen_stop_cnt = spin_cmd->stop_cnt;
        s_v2.faults = hw_faults |
                      (spin_cmd->cmd_rejected ? RM_SPIN_FAULT_CMD_REJECTED : 0U) |
                      (spin_cmd->proto_conflict ? RM_SPIN_FAULT_PROTO_CONFLICT : 0U);
        return;
    }

    if (s_v2.state == V2_STATE_ESTOP)
    {
        s_v2.state = V2_STATE_DISARMED;
        s_v2.last_seen_stop_cnt = spin_cmd->stop_cnt;
    }

    if (!radar_nav_mode)
    {
        s_v2.state = V2_STATE_DISARMED;
        s_v2.active_mode = RM_SPIN_MODE_STOP;
        s_v2.chassis_spin_active = false;
        s_v2.hold_yaw_latched = false;
        s_v2.cmd_timeout_latched = false;
        s_v2.last_seen_stop_cnt = spin_cmd->stop_cnt;
        s_v2.faults = hw_faults |
                      (spin_cmd->cmd_rejected ? RM_SPIN_FAULT_CMD_REJECTED : 0U) |
                      (spin_cmd->proto_conflict ? RM_SPIN_FAULT_PROTO_CONFLICT : 0U);
        return;
    }

    /* Check command TTL expiry while actively executing HOLD / PATROL */
    if ((s_v2.state == V2_STATE_HOLD || s_v2.state == V2_STATE_PATROL) &&
        spin_cmd->motion_fresh == 0U && spin_cmd->is_stop == 0U)
    {
        s_v2.cmd_timeout_latched = true;
    }

    faults = hw_faults |
             (s_v2.cmd_timeout_latched ? RM_SPIN_FAULT_CMD_TIMEOUT : 0U) |
             (spin_cmd->cmd_rejected ? RM_SPIN_FAULT_CMD_REJECTED : 0U) |
             (spin_cmd->proto_conflict ? RM_SPIN_FAULT_PROTO_CONFLICT : 0U);
    s_v2.faults = faults;

    if (faults != 0U)
    {
        if (s_v2.state != V2_STATE_FAULT_STOP)
        {
            s_v2.state = V2_STATE_FAULT_STOP;
            s_v2.fault_stop_cnt = spin_cmd->stop_cnt;
        }
        else if (hw_faults == 0U && spin_cmd->cmd_rejected == 0U &&
                 spin_cmd->proto_conflict == 0U &&
                 spin_cmd->stop_cnt != s_v2.fault_stop_cnt)
        {
            /* Comm timeout cleared by new legal STOP after fault cause resolved */
            s_v2.cmd_timeout_latched = false;
            s_v2.faults = 0U;
            s_v2.state = V2_STATE_ARMED_STOP;
            s_v2.armed_motion_cnt = spin_cmd->motion_cnt;
        }

        if (s_v2.state == V2_STATE_FAULT_STOP)
        {
            s_v2.active_mode = RM_SPIN_MODE_STOP;
            s_v2.chassis_spin_active = false;
            s_v2.hold_yaw_latched = false;
            return;
        }
    }

    /* faults == 0 in radar_nav_mode */
    if (s_v2.state == V2_STATE_FAULT_STOP)
    {
        if (spin_cmd->stop_cnt != s_v2.fault_stop_cnt)
        {
            s_v2.state = V2_STATE_ARMED_STOP;
            s_v2.armed_motion_cnt = spin_cmd->motion_cnt;
        }
        else
        {
            s_v2.active_mode = RM_SPIN_MODE_STOP;
            s_v2.chassis_spin_active = false;
            s_v2.hold_yaw_latched = false;
            return;
        }
    }

    if (s_v2.state == V2_STATE_DISARMED)
    {
        s_v2.active_mode = RM_SPIN_MODE_STOP;
        s_v2.chassis_spin_active = false;
        s_v2.hold_yaw_latched = false;
        if (spin_cmd->have_seq != 0U && spin_cmd->link_online != 0U &&
            spin_cmd->is_stop != 0U && spin_cmd->stop_cnt != s_v2.last_seen_stop_cnt)
        {
            s_v2.state = V2_STATE_ARMED_STOP;
            s_v2.armed_motion_cnt = spin_cmd->motion_cnt;
        }
        return;
    }

    /* ARMED_STOP / HOLD / PATROL */
    if (spin_cmd->link_online == 0U)
    {
        s_v2.state = V2_STATE_DISARMED;
        s_v2.active_mode = RM_SPIN_MODE_STOP;
        s_v2.chassis_spin_active = false;
        s_v2.hold_yaw_latched = false;
        s_v2.last_seen_stop_cnt = spin_cmd->stop_cnt;
        return;
    }

    if (spin_cmd->is_stop != 0U || spin_cmd->motion_fresh == 0U)
    {
        s_v2.state = V2_STATE_ARMED_STOP;
        s_v2.armed_motion_cnt = spin_cmd->motion_cnt;
        s_v2.active_mode = RM_SPIN_MODE_STOP;
        s_v2.chassis_spin_active = false;
        s_v2.hold_yaw_latched = false;
        return;
    }

    /* Only execute a brand-new enabled motion command arriving AFTER STOP handshake */
    if (spin_cmd->motion_cnt == s_v2.armed_motion_cnt)
    {
        s_v2.active_mode = RM_SPIN_MODE_STOP;
        s_v2.chassis_spin_active = false;
        s_v2.hold_yaw_latched = false;
        return;
    }

    if (spin_cmd->mode == RM_SPIN_MODE_HOLD)
    {
        if (s_v2.state != V2_STATE_HOLD || !s_v2.hold_yaw_latched)
        {
            s_v2.hold_yaw_rad = world_yaw_rad;
            s_v2.hold_yaw_latched = true;
        }
        s_v2.state = V2_STATE_HOLD;
        s_v2.active_mode = RM_SPIN_MODE_HOLD;
    }
    else if (spin_cmd->mode == RM_SPIN_MODE_PATROL)
    {
        if (s_v2.state != V2_STATE_PATROL)
        {
            /* Start PATROL smoothly from current heading */
            uint8_t k;
            s_imu_yaw.yaw_target_rad = world_yaw_rad;
            for (k = 0U; k < CHASSIS_DELAY_RING_LEN; ++k)
            {
                s_imu_yaw.ring_target[k] = world_yaw_rad;
                s_imu_yaw.ring_stick[k] = 0.0f;
            }
        }
        s_v2.hold_yaw_latched = false;
        s_v2.state = V2_STATE_PATROL;
        s_v2.active_mode = RM_SPIN_MODE_PATROL;
    }
    else
    {
        s_v2.state = V2_STATE_ARMED_STOP;
        s_v2.active_mode = RM_SPIN_MODE_STOP;
        s_v2.chassis_spin_active = false;
        s_v2.hold_yaw_latched = false;
        return;
    }

    s_v2.chassis_spin_active = ((spin_cmd->flags & RM_SPIN_CMD_CHASSIS_SPIN_REQ) != 0U) &&
                               (fabsf(spin_cmd->chassis_rate_rads) > 0.0001f);
}

static void control_cycle(DriveState_t *state, uint32_t now, uint32_t interval,
                          float world_yaw_rad, float world_gyro_z_rads,
                          float world_pitch_rad, float enc_pitch_rad,
                          bool imu_online, bool lqr_heading_ok,
                          const PitchMotorFeedback_t *pitch_fb,
                          VisionCommand_t cmd,
                          RadarNavCommand_t nav_cmd,
                          SpinNavCommand_t spin_cmd,
                          bool yaw_online, const ChassisYawFeedback_t *yaw_fb)
{
    ChassisRemote_t remote;
    uint8_t mode;
    float heading = 0.0f;
    float heading_cmd = 0.0f;
    int16_t speeds[WHEEL_COUNT] = {0};
    uint16_t angles[WHEEL_COUNT] = {0};
    float forward, left, turn;
    float custom_spin_rads = 0.0f;
    bool radar_nav_mode;
    bool spintop_mode;
    bool wheels_ok;
    uint16_t hw_faults;

    dbg_vision.nav_active = 0U;

    if (interval >= CHASSIS_CONTROL_GAP_MS)
    {
        dbg_chassis_stop_reason = DRIVE_CONTROL_LATE;
        s_auto.phase = AUTO_IDLE;
        state->phase = DRIVE_READY;
        stop_all_motion(now);
        return;
    }

    ChassisLink_GetRemote(&remote);
    mode = (CHASSIS_MODE_SWITCH == 1U) ? remote.switch_high : remote.switch_low;
    wheels_ok = (s_debug_frame.motor[0].online != 0U && s_debug_frame.motor[1].online != 0U &&
                 s_debug_frame.motor[2].online != 0U && s_debug_frame.motor[3].online != 0U);
    hw_faults = compute_v2_hw_faults(&remote, mode, imu_online, yaw_online, yaw_fb, wheels_ok, true);
    radar_nav_mode = (remote.online != 0U && mode == CHASSIS_REMOTE_SWITCH_MID &&
                      remote.switch_low == CHASSIS_SUBMODE_DOWN && s_auto.phase == AUTO_IDLE);
    update_v2_state_machine(radar_nav_mode, hw_faults, world_yaw_rad, &spin_cmd);

    /* Active HL switch on live RC is ALWAYS immediate hardware E-Stop! */
    if (remote.online != 0U && mode == VISION_REMOTE_SWITCH_HL)
    {
        s_auto.phase = AUTO_IDLE;
        s_robot_mode = DEBUG_ROBOT_MODE_HL_SAFE;
        s_pitch_target_rad = world_pitch_rad;
        MotorPower_Cut();
        state->power_on = false;
        state->phase = DRIVE_READY;
        stop_all_motion(now);
        return;
    }

    /* Execute bounded UART7 autonomous tuning maneuver when RC is off or in CL+DOWN standby. */
    if (s_auto.phase != AUTO_IDLE &&
        (remote.online == 0U ||
         (mode == CHASSIS_REMOTE_SWITCH_MID && remote.switch_low == CHASSIS_SUBMODE_DOWN)))
    {
        run_auto_maneuver(state, now, world_yaw_rad, world_gyro_z_rads,
                          imu_online, lqr_heading_ok);
        return;
    }
    s_auto.phase = AUTO_IDLE;

    /* Remote offline with no active autonomous maneuver: keep XT30 motor power safely off. */
    if (remote.online == 0U)
    {
        dbg_chassis_stop_reason = DRIVE_REMOTE_LOST;
        s_robot_mode = DEBUG_ROBOT_MODE_HL_SAFE;
        s_pitch_target_rad = world_pitch_rad;
        MotorPower_Cut();
        state->power_on = false;
        state->phase = DRIVE_READY;
        stop_all_motion(now);
        return;
    }

    /* Enable XT30 motor power when entering CL or OFF, with a brief non-latching settle delay. */
    if (!state->power_on)
    {
        MotorPower_Enable();
        state->power_on = true;
        state->power_since = now;
        state->phase = DRIVE_READY;
        stop_all_motion(now);
        return;
    }
    if (now - state->power_since < POWER_SETTLE_MS)
    {
        stop_all_motion(now);
        return;
    }

    /* OFF switch: chassis stopped, dual-axis vision tracking active. */
    if (mode == VISION_REMOTE_SWITCH_OFF)
    {
        s_robot_mode = DEBUG_ROBOT_MODE_VISION;
        state->phase = DRIVE_READY;
        stop_wheels();
        vision_track_cycle(now, world_yaw_rad, world_gyro_z_rads, world_pitch_rad, enc_pitch_rad,
                           imu_online, pitch_fb, cmd);
        return;
    }

    /* Unknown switch value: keep outputs zeroed. */
    if (mode != CHASSIS_REMOTE_SWITCH_MID)
    {
        s_robot_mode = DEBUG_ROBOT_MODE_STANDBY;
        state->phase = DRIVE_READY;
        stop_all_motion(now);
        return;
    }

    /* CL switch: right switch (switch_low) selects sub-mode:
       DOWN (2 / ATTI): USB radar autonomous chassis control (0x02) + IMU-stabilized Big Yaw
       MID  (3)       : full-speed manual spintop + 360-deg IMU-stabilized Big Yaw
       UP   (1)       : normal manual drive + 360-deg IMU-stabilized Big Yaw */
    dbg_vision.track_active = 0U;
    s_pitch_target_rad = world_pitch_rad;
    stop_pitch_motor();

    radar_nav_mode = (remote.switch_low == CHASSIS_SUBMODE_DOWN);
    {
        const bool v2_active = radar_nav_mode &&
                               (s_v2.state == V2_STATE_HOLD || s_v2.state == V2_STATE_PATROL);
        const bool v1_active = radar_nav_mode && !v2_active && (spin_cmd.have_seq == 0U) &&
                               (nav_cmd.online != 0U && nav_cmd.enable != 0U);

        spintop_mode = radar_nav_mode
                           ? (v2_active ? s_v2.chassis_spin_active
                                        : (v1_active && nav_cmd.spintop != 0U))
                           : (remote.switch_low == CHASSIS_SUBMODE_MID);
        s_robot_mode = radar_nav_mode
                           ? DEBUG_ROBOT_MODE_RADAR_NAV
                           : (spintop_mode ? DEBUG_ROBOT_MODE_SPINTOP : DEBUG_ROBOT_MODE_NORMAL_IMU);

#if CAMERA_YAW_ACTIVE
        if (radar_nav_mode && s_v2.state == V2_STATE_HOLD)
        {
            if (imu_online)
            {
                imu_yaw_cycle(now, world_yaw_rad, world_gyro_z_rads, 0.0f,
                              true, s_v2.hold_yaw_rad, 0.0f);
            }
            else
            {
                reset_imu_yaw();
                stop_camera_yaw(now);
            }
        }
        else if (radar_nav_mode && s_v2.state == V2_STATE_PATROL)
        {
            if (imu_online)
            {
                imu_yaw_cycle(now, world_yaw_rad, world_gyro_z_rads, spin_cmd.patrol_rate_rads,
                              false, 0.0f, 0.0f);
            }
            else
            {
                reset_imu_yaw();
                stop_camera_yaw(now);
            }
        }
        else
        {
            const float yaw_stick = CHASSIS_CAMERA_YAW_UP_SIGN *
                                    stick_axis(remote.channels[CHASSIS_CAMERA_YAW_CHANNEL]);
            const float omega_stick = yaw_stick * CHASSIS_CAMERA_YAW_SPEED_RAD_S;

            if (imu_online)
            {
                imu_yaw_cycle(now, world_yaw_rad, world_gyro_z_rads, omega_stick,
                              false, 0.0f, 0.0f);
            }
            else if (spintop_mode)
            {
                /* Spintop requires IMU to stabilize heading; wait safely until IMU is online. */
                reset_imu_yaw();
                stop_camera_yaw(now);
                stop_wheels();
                return;
            }
            else
            {
                reset_imu_yaw();
                fallback_yaw_cycle(now, omega_stick);
            }
        }
#else
        (void)world_gyro_z_rads;
#endif

        if (!chassis_feedback(&heading, speeds, angles))
        {
            dbg_chassis_stop_reason = DRIVE_FEEDBACK_LOST;
            stop_wheels();
            return;
        }

        heading_cmd = heading;
        if (radar_nav_mode)
        {
            if (v2_active)
            {
                const float max_v_mps = fmaxf(0.10f, s_tune.max_translate_rpm * MPS_PER_ROTOR_RPM);

                forward = fminf(fmaxf(spin_cmd.vx_gimbal_mps / max_v_mps, -1.0f), 1.0f);
                left = fminf(fmaxf(spin_cmd.vy_gimbal_mps / max_v_mps, -1.0f), 1.0f);
                if (s_v2.chassis_spin_active)
                {
#if CAMERA_YAW_ACTIVE
                    if (!s_imu_yaw.active)
                    {
                        stop_wheels();
                        return;
                    }
#endif
                    turn = (spin_cmd.chassis_rate_rads >= 0.0f) ? 1.0f : -1.0f;
                    custom_spin_rads = spin_cmd.chassis_rate_rads;
                }
                else
                {
                    turn = 0.0f;
                    custom_spin_rads = 0.0f;
                }
                dbg_vision.nav_active = 1U;
            }
            else if (v1_active)
            {
                const float max_v_mps = fmaxf(0.10f, s_tune.max_translate_rpm * MPS_PER_ROTOR_RPM);
                const float max_w_rads = fmaxf(0.50f, s_tune.max_translate_rpm * CHASSIS_WHEEL_TURN_RADS_PER_RPM);

                forward = fminf(fmaxf(nav_cmd.vx_mps / max_v_mps, -1.0f), 1.0f);
                left = fminf(fmaxf(nav_cmd.vy_mps / max_v_mps, -1.0f), 1.0f);
                if (spintop_mode)
                {
#if CAMERA_YAW_ACTIVE
                    if (!s_imu_yaw.active)
                    {
                        stop_wheels();
                        return;
                    }
#endif
                    turn = CHASSIS_SPINTOP_TURN;
                }
                else
                {
                    turn = fminf(fmaxf(nav_cmd.wz_rads / max_w_rads, -1.0f), 1.0f);
                    if (nav_cmd.frame_chassis != 0U)
                    {
                        heading_cmd = 0.0f;
                    }
                }
                dbg_vision.nav_active = 1U;
            }
            else
            {
                /* V2 STOP / DISARMED / FAULT_STOP or V1 timeout: active MIT brake to zero */
                forward = 0.0f;
                left = 0.0f;
                turn = 0.0f;
                spintop_mode = false;
                custom_spin_rads = 0.0f;
            }
        }
        else
        {
            forward = CHASSIS_FORWARD_SIGN * stick_axis(remote.channels[CHASSIS_FORWARD_CHANNEL]);
            left = CHASSIS_LEFT_SIGN * stick_axis(remote.channels[CHASSIS_LEFT_CHANNEL]);

            if (spintop_mode)
            {
#if CAMERA_YAW_ACTIVE
                if (!s_imu_yaw.active)
                {
                    stop_wheels();
                    return;
                }
#endif
                turn = CHASSIS_SPINTOP_TURN;
            }
            else
            {
                turn = CHASSIS_TURN_SIGN * stick_axis(remote.channels[CHASSIS_TURN_CHANNEL]);
            }
        }
    }

    if (!spintop_mode && forward == 0.0f && left == 0.0f && turn == 0.0f)
    {
        if (state->phase == DRIVE_ACTIVE)
        {
            state->phase = DRIVE_BRAKING;
            state->brake_started = now;
        }
        if (state->phase == DRIVE_BRAKING && now - state->brake_started < CHASSIS_BRAKE_TIMEOUT_MS)
        {
            brake_wheels(state, speeds, angles);
        }
        else
        {
            state->phase = DRIVE_READY;
            stop_wheels();
        }
    }
    else
    {
        state->phase = DRIVE_ACTIVE;
        drive_wheels_lqr(heading_cmd, forward, left, turn, spintop_mode, custom_spin_rads,
                         lqr_heading_ok, speeds, angles);
    }
}

static void process_debug_actions(const DriveState_t *state, uint32_t now, float world_yaw_rad)
{
    const uint8_t actions = DebugLink_ConsumeActions();

    if ((actions & DEBUG_ACTION_RESET_ODOM) != 0U)
    {
        memset(&s_odom, 0, sizeof(s_odom));
    }
    if ((actions & DEBUG_ACTION_RESET_STATS) != 0U)
    {
        ChassisLink_ResetStats();
    }
    if ((actions & DEBUG_ACTION_TUNE_DEFAULT) != 0U)
    {
        load_default_tune_params();
    }
    if ((actions & DEBUG_ACTION_TUNE_UPDATED) != 0U)
    {
        DebugLink_GetTuneParams(&s_tune);
        apply_tune_to_pids();
    }
    if ((actions & DEBUG_ACTION_MANEUVER_ABORT) != 0U)
    {
        s_auto.phase = AUTO_IDLE;
    }
    if ((actions & DEBUG_ACTION_MANEUVER_NEW) != 0U)
    {
        DebugLink_GetManeuverCmd(&s_auto.cmd);
        s_auto.locked_world_yaw_rad = world_yaw_rad;
        s_auto.phase = AUTO_POWER_SETTLE;
        s_auto.phase_since = state->power_on ? (now - 80U) : now;
    }
}

static void update_telemetry_and_publish(const DriveState_t *state, uint32_t now,
                                         const ImuSerialSample_t *imu, bool imu_online,
                                         const ChassisYawFeedback_t *yaw_fb, bool yaw_online,
                                         const PitchMotorFeedback_t *pitch_fb,
                                         const VisionCommand_t *vcmd,
                                         float world_yaw_rad, float world_gyro_z_rads,
                                         float world_pitch_rad, float enc_pitch_rad,
                                         float world_roll_rad)
{
    ChassisCanFrame_t wframe;
    float sum_fwd = 0.0f;
    float sum_left = 0.0f;
    uint8_t online_wheels = 0U;
    uint8_t w;

    /* Update 1 kHz Mecanum forward kinematics & local world-frame odometry. */
    for (w = 0U; w < WHEEL_COUNT; ++w)
    {
        const uint8_t node = s_wheels[w].node;
        const uint8_t slot = (uint8_t)(node - 1U);
        DebugWireMotor_t *m = &s_debug_frame.motor[slot];

        m->target_rpm = s_wheel_target[w] / M3508_GEAR_RATIO;
        m->output_current = s_wheel_cmd_current[w];
        if (motor_feedback(C620_FEEDBACK_BASE + node, now, &wframe))
        {
            const int16_t r_rpm = (int16_t)read_be16(&wframe.data[2]);
            m->rotor_angle = read_be16(&wframe.data[0]);
            m->rotor_rpm = r_rpm;
            m->wheel_rpm = (float)r_rpm / M3508_GEAR_RATIO;
            m->torque_current = (int16_t)read_be16(&wframe.data[4]);
            m->temperature = wframe.data[6];
            m->online = 1U;
            sum_fwd += s_wheels[w].forward * (float)r_rpm;
            sum_left += s_wheels[w].left * (float)r_rpm;
            ++online_wheels;
        }
        else
        {
            m->online = 0U;
            m->wheel_rpm = 0.0f;
            m->rotor_rpm = 0;
            m->torque_current = 0;
        }
    }

    if (online_wheels == WHEEL_COUNT)
    {
        const float v_ch_fwd = 0.25f * sum_fwd * MPS_PER_ROTOR_RPM;
        const float v_ch_left = 0.25f * sum_left * MPS_PER_ROTOR_RPM;
        const float ch_yaw = (imu_online && s_yaw_heading.initialized)
                                 ? s_ch_lqr.ch_yaw_rad
                                 : 0.0f;
        const float c = cosf(ch_yaw);
        const float s = sinf(ch_yaw);
        const float vx_world = c * v_ch_fwd - s * v_ch_left;
        const float vy_world_left = s * v_ch_fwd + c * v_ch_left;

        s_odom.forward_mps = v_ch_fwd;
        s_odom.right_mps = -v_ch_left;
        s_odom.x_m += vx_world * CONTROL_DT;
        s_odom.y_m += (-vy_world_left) * CONTROL_DT;
        s_odom.distance_m += sqrtf(v_ch_fwd * v_ch_fwd + v_ch_left * v_ch_left) * CONTROL_DT;
    }
    else
    {
        s_odom.forward_mps = 0.0f;
        s_odom.right_mps = 0.0f;
    }

    if (DebugLink_ShouldPublish(now) == 0U)
    {
        return;
    }

    {
        ChassisRemote_t rc;
        ChassisCanStats_t cstats;
        uint8_t yaw_ctrl_state = 0U;
        float yaw_err_deg = 0.0f;

        ChassisLink_GetRemote(&rc);
        ChassisLink_GetCanStats(&cstats);

        s_debug_frame.tick_ms = now;

        /* IMU */
        s_debug_frame.imu.gyro_dps[0] = imu->gyro_dps[0];
        s_debug_frame.imu.gyro_dps[1] = imu->gyro_dps[1];
        s_debug_frame.imu.gyro_dps[2] = imu->gyro_dps[2];
        s_debug_frame.imu.accel_mps2[0] = imu->accel_mps2[0];
        s_debug_frame.imu.accel_mps2[1] = imu->accel_mps2[1];
        s_debug_frame.imu.accel_mps2[2] = imu->accel_mps2[2];
        s_debug_frame.imu.yaw_deg = world_yaw_rad * RAD_TO_DEG_F;
        s_debug_frame.imu.yaw_rate_dps = world_gyro_z_rads * RAD_TO_DEG_F;
        s_debug_frame.imu.temperature_c = imu->temp_c;
        s_debug_frame.imu.sample_count = imu->valid_frames;
        s_debug_frame.imu.error_count = imu->rejected_frames + imu->uart_errors;
        s_debug_frame.imu.online = imu_online ? 1U : 0U;
        s_debug_frame.imu.calibrated = imu_online ? 1U : 0U;

        /* Big Yaw */
#if CAMERA_YAW_ACTIVE
        if (yaw_online && yaw_fb->status > 1U)
        {
            yaw_ctrl_state = 4U;
        }
        else if (s_camera_yaw.phase == CAMERA_YAW_HOLDING)
        {
            yaw_ctrl_state = 3U;
        }
        else if (s_camera_yaw.phase == CAMERA_YAW_STARTING)
        {
            yaw_ctrl_state = 2U;
        }
        else if (s_camera_yaw.phase == CAMERA_YAW_PREPARED)
        {
            yaw_ctrl_state = 1U;
        }
        if (s_imu_yaw.active)
        {
            yaw_err_deg = wrap_pi(s_imu_yaw.yaw_target_rad - world_yaw_rad) * RAD_TO_DEG_F;
        }
        s_debug_frame.yaw.target_angle_rad = s_imu_yaw.active ? s_imu_yaw.yaw_target_rad : world_yaw_rad;
        s_debug_frame.yaw.target_rate_rps = s_imu_yaw.active ? s_imu_yaw.world_rate_cmd : 0.0f;
        s_debug_frame.yaw.requested_rate_rps = s_imu_yaw.active ? s_imu_yaw.omega_rel_cmd : 0.0f;
#else
        s_debug_frame.yaw.target_angle_rad = world_yaw_rad;
        s_debug_frame.yaw.target_rate_rps = 0.0f;
        s_debug_frame.yaw.requested_rate_rps = 0.0f;
#endif
        s_debug_frame.yaw.relative_angle_rad = s_yaw_heading.heading_rad;
        s_debug_frame.yaw.position_rad = yaw_online
            ? (((float)yaw_fb->position_raw - 32767.5f) * DM_POSITION_RADIANS_PER_COUNT)
            : 0.0f;
        s_debug_frame.yaw.velocity_rps = yaw_online
            ? ((float)CHASSIS_YAW_SIGN * yaw_fb->velocity_rads)
            : 0.0f;
        s_debug_frame.yaw.torque_nm = yaw_online
            ? ((float)CHASSIS_YAW_SIGN * yaw_fb->torque_nm)
            : 0.0f;
        s_debug_frame.yaw.angle_rad = world_yaw_rad;
        s_debug_frame.yaw.mos_temperature = yaw_online ? yaw_fb->mos_temp : 0U;
        s_debug_frame.yaw.coil_temperature = yaw_online ? yaw_fb->coil_temp : 0U;
        s_debug_frame.yaw.fault_mask = (yaw_online ? 0U : 8U) |
                                       ((yaw_online && yaw_fb->status > 1U) ? 16U : 0U) |
                                       (imu_online ? 0U : 4U);
        s_debug_frame.yaw.motor_state = yaw_online ? yaw_fb->status : 0U;
        s_debug_frame.yaw.control_state = yaw_ctrl_state;
        s_debug_frame.yaw.enabled = (yaw_online && yaw_fb->status == 1U) ? 1U : 0U;
        s_debug_frame.yaw.online = yaw_online ? 1U : 0U;
        s_debug_frame.yaw.position_valid = s_yaw_heading.initialized ? 1U : 0U;

        s_debug_frame.yaw_position_raw = yaw_online ? yaw_fb->position_raw : 0U;
        s_debug_frame.yaw_velocity_raw = yaw_online ? yaw_fb->velocity_raw : 0U;
        s_debug_frame.yaw_torque_raw = yaw_online ? yaw_fb->torque_raw : 0U;

        /* Remote */
        s_debug_frame.rc.channel[0] = rc.channels[0];
        s_debug_frame.rc.channel[1] = rc.channels[1];
        s_debug_frame.rc.channel[2] = rc.channels[2];
        s_debug_frame.rc.channel[3] = rc.channels[3];
        s_debug_frame.rc.channel[4] = rc.wheel;
        s_debug_frame.rc.switch_position[0] = rc.switch_high;
        s_debug_frame.rc.switch_position[1] = rc.switch_low;
        s_debug_frame.rc.online = rc.online;
        s_debug_frame.rc.frame_count = rc.frames;
        s_debug_frame.rc.invalid_frame_count = rc.rejected;
        s_debug_frame.rc.uart_error_count = rc.uart_errors;

        /* Chassis & Odometry */
        s_debug_frame.chassis.forward_mps = s_odom.forward_mps;
        s_debug_frame.chassis.right_mps = s_odom.right_mps;
        s_debug_frame.chassis.x_m = s_odom.x_m;
        s_debug_frame.chassis.y_m = s_odom.y_m;
        s_debug_frame.chassis.heading_rad = (imu_online && s_yaw_heading.initialized)
            ? s_ch_lqr.ch_yaw_rad
            : s_yaw_heading.heading_rad;
        s_debug_frame.chassis.distance_m = s_odom.distance_m;
        s_debug_frame.chassis.speed_scale = s_last_speed_scale;
        s_debug_frame.chassis.heading_error_deg =
            (fabsf(s_ch_lqr.last_err_deg) > 0.001f) ? s_ch_lqr.last_err_deg : yaw_err_deg;
        s_debug_frame.chassis.heading_correction_rpm = s_ch_lqr.last_corr_rpm;
        s_debug_frame.chassis.control_mode = 1U | 2U;
        s_debug_frame.chassis.active_mask = (state->power_on ? 1U : 0U) |
                                            ((yaw_ctrl_state == 3U) ? 2U : 0U) |
                                            ((s_robot_mode == DEBUG_ROBOT_MODE_SPINTOP) ? 8U : 0U);

        /* CAN1 stats & enable flags */
        s_debug_frame.can.tx_count = cstats.tx_count;
        s_debug_frame.can.tx_error_count = cstats.tx_error_count;
        s_debug_frame.can.rx_count = cstats.rx_count;
        s_debug_frame.can.rx_error_count = cstats.rx_error_count;
        s_debug_frame.can.rx_lost_count = cstats.rx_lost_count;

        s_debug_frame.m3508_enabled = (state->power_on && online_wheels > 0U) ? 1U : 0U;
        s_debug_frame.sbus_control_enabled = (rc.online != 0U && s_robot_mode != DEBUG_ROBOT_MODE_HL_SAFE) ? 1U : 0U;
        s_debug_frame.yaw_enabled = s_debug_frame.yaw.enabled;
        s_debug_frame.usb_ready = (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED) ? 1U : 0U;

        /* CAN2 GM6020: slot 0 = 0x205 (unused), slot 1 = 0x206 (Pitch GM6020 ID=2) */
        memset(&s_debug_frame.gm6020[0], 0, sizeof(s_debug_frame.gm6020[0]));
        s_debug_frame.gm6020[1].rotor_angle = pitch_fb->angle;
        s_debug_frame.gm6020[1].rotor_rpm = pitch_fb->speed_rpm;
        s_debug_frame.gm6020[1].torque_current_raw = pitch_fb->current;
        s_debug_frame.gm6020[1].temperature = pitch_fb->temp_c;
        s_debug_frame.gm6020[1].online = pitch_fb->online;
        s_debug_frame.gm6020[1].last_feedback_ms = pitch_fb->last_tick;
        s_debug_frame.gm6020[1].rx_count = pitch_fb->frames;

        /* V4 Extension: Pitch closed-loop + USB Vision auto-aim + Robot mode */
        s_debug_frame.ext.world_pitch_rad = world_pitch_rad;
        s_debug_frame.ext.enc_pitch_rad = enc_pitch_rad;
        s_debug_frame.ext.target_pitch_rad = s_pitch_target_rad;
        s_debug_frame.ext.world_roll_rad = world_roll_rad;
        s_debug_frame.ext.vision_cmd_yaw_rad = vcmd->yaw;
        s_debug_frame.ext.vision_cmd_pitch_rad = vcmd->pitch;
        s_debug_frame.ext.vision_distance_m = vcmd->distance;
        s_debug_frame.ext.vision_rx_valid_cnt = dbg_vision.rx_valid_cnt;
        s_debug_frame.ext.vision_tx_ok_cnt = dbg_vision.tx_ok_cnt;
        s_debug_frame.ext.pitch_cmd_out = dbg_vision.pitch_cmd_out;
        s_debug_frame.ext.vision_rx_crc_err = (uint16_t)(dbg_vision.rx_crc_err_cnt & 0xFFFFU);
        s_debug_frame.ext.vision_online = vcmd->online;
        s_debug_frame.ext.vision_tracking = vcmd->tracking;
        s_debug_frame.ext.vision_track_active = dbg_vision.track_active;
        s_debug_frame.ext.robot_mode = s_robot_mode;

        (void)DebugLink_PublishFrame(&s_debug_frame);
    }
}

static bool start_watchdog(void)
{
    const uint32_t start = HAL_GetTick();

    LL_IWDG_Enable(IWDG1);
    LL_IWDG_EnableWriteAccess(IWDG1);
    LL_IWDG_SetPrescaler(IWDG1, LL_IWDG_PRESCALER_4);
    LL_IWDG_SetReloadCounter(IWDG1, WATCHDOG_RELOAD);
    while (LL_IWDG_IsReady(IWDG1) == 0U)
    {
        if (HAL_GetTick() - start >= CHASSIS_CONTROL_GAP_MS)
        {
            return false;
        }
    }
    LL_IWDG_ReloadCounter(IWDG1);
    return true;
}

void ChassisControl_Task(void *argument)
{
    const bool configured = CHASSIS_DRIVE_ENABLE == 1U &&
        hardware_mapping_valid(CHASSIS_MODE_SWITCH, CHASSIS_YAW_FEEDBACK_ID,
                               CHASSIS_YAW_FORWARD_RAW, CHASSIS_YAW_SIGN);
    const bool watchdog_ready = configured && start_watchdog();
    uint32_t deadline = osKernelGetTickCount();
    uint32_t previous_tick = deadline;
    uint32_t last_yaw_request = HAL_GetTick() - CHASSIS_YAW_QUERY_MS;
    uint32_t last_vision_tx = HAL_GetTick() - VISION_TX_PERIOD_MS;
    uint32_t last_nav_tx = HAL_GetTick() - RADAR_NAV_TX_PERIOD_MS;
    uint32_t last_spin_tx = HAL_GetTick() - RADAR_SPIN_TX_PERIOD_MS;
    DriveState_t state = {
        .phase = DRIVE_READY,
        .power_on = false,
    };
    uint8_t i;

    (void)argument;
    if (configured && !watchdog_ready)
    {
        dbg_chassis_stop_reason = DRIVE_WATCHDOG_FAILED;
    }
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        PID_Init(&s_wheel_pid[i], CHASSIS_WHEEL_KP, CHASSIS_WHEEL_KI, CHASSIS_WHEEL_KD,
                 CHASSIS_MAX_CURRENT, CHASSIS_WHEEL_I_LIMIT);
    }
    load_default_tune_params();
    PID_Init(&s_pitch_pid, VISION_PITCH_KP, VISION_PITCH_KI, VISION_PITCH_KD,
             VISION_PITCH_OUT_LIMIT, VISION_PITCH_I_LIMIT);

    for (;;)
    {
        uint32_t now;
        uint32_t tick;
        ImuSerialSample_t imu;
        PitchMotorFeedback_t pitch_fb;
        ChassisYawFeedback_t yaw_fb;
        VisionCommand_t vcmd;
        RadarNavCommand_t nav_cmd;
        SpinNavCommand_t spin_cmd;
        bool imu_online;
        bool yaw_online;
        float world_yaw_rad;
        float world_gyro_z_rads;
        float world_pitch_rad;
        float world_roll_rad;
        float enc_pitch_rad;

        ChassisLink_PollCan();
        PitchMotor_Poll();
        ImuSerial_GetSample(&imu);
        now = HAL_GetTick();
        tick = osKernelGetTickCount();

        imu_online = (imu.ready != 0U && imu.valid_frames != 0U &&
                      (now - imu.last_rx_ms) < VISION_IMU_TIMEOUT_MS);
        (void)PitchMotor_GetFeedback(&pitch_fb, now);
        yaw_online = (ChassisLink_GetYaw(&yaw_fb) != 0U);
        if (yaw_online)
        {
            update_yaw_heading(&yaw_fb);
        }
        else
        {
            s_yaw_heading.initialized = false;
        }

        /* Fuse world attitude in ROS REP 103 radians:
           yaw   = IMU world yaw (left positive)
           pitch = IMU base pitch + Pitch GM6020 relative encoder angle (down positive)
           roll  = IMU world roll (right-tilt positive) */
        world_yaw_rad = wrap_pi(VISION_IMU_YAW_SIGN * ((float)imu.yaw_mdeg * 0.001f * DEG_TO_RAD_F));
        world_gyro_z_rads = VISION_IMU_YAW_SIGN * ((float)imu.gyro_z_mdegs * 0.001f * DEG_TO_RAD_F);
        update_chassis_state_estimate(now, imu_online, yaw_online, &yaw_fb,
                                      world_yaw_rad, world_gyro_z_rads);
        enc_pitch_rad = (pitch_fb.frames != 0U)
            ? (VISION_PITCH_ENC_SIGN *
               wrap_pi((float)((int32_t)pitch_fb.angle - (int32_t)VISION_PITCH_LEVEL_ENC) /
                       COUNTS_PER_RAD_F))
            : 0.0f;
        world_pitch_rad = VISION_IMU_PITCH_SIGN * ((float)imu.pitch_mdeg * 0.001f * DEG_TO_RAD_F) +
                          enc_pitch_rad;
        world_roll_rad = wrap_pi(VISION_IMU_ROLL_SIGN * ((float)imu.roll_mdeg * 0.001f * DEG_TO_RAD_F));

        VisionLink_GetCommand(&vcmd);
        VisionLink_GetRadarNavCommand(&nav_cmd);
        VisionLink_GetSpinNavCommand(&spin_cmd);
        dbg_vision.imu_online      = imu_online ? 1U : 0U;
        dbg_vision.pitch_online    = pitch_fb.online;
        dbg_vision.yaw_online      = yaw_online ? 1U : 0U;
        dbg_vision.pitch_enc_raw   = pitch_fb.angle;
        dbg_vision.yaw_enc_raw     = yaw_online ? yaw_fb.position_raw : 0U;
        dbg_vision.state_yaw_rad   = world_yaw_rad;
        dbg_vision.state_pitch_rad = world_pitch_rad;
        dbg_vision.state_roll_rad  = world_roll_rad;
        dbg_vision.rx_online       = vcmd.online;
        dbg_vision.rx_tracking     = vcmd.tracking;
        dbg_vision.cmd_yaw_rad     = vcmd.yaw;
        dbg_vision.cmd_pitch_rad   = vcmd.pitch;
        dbg_vision.nav_online      = (spin_cmd.link_online != 0U || nav_cmd.online != 0U) ? 1U : 0U;
        dbg_vision.nav_flags       = (spin_cmd.have_seq != 0U)
                                         ? spin_cmd.flags
                                         : (uint8_t)((nav_cmd.enable ? RM_NAV_FLAG_ENABLE : 0U) |
                                                     (nav_cmd.spintop ? RM_NAV_FLAG_SPINTOP : 0U) |
                                                     (nav_cmd.frame_chassis ? RM_NAV_FLAG_FRAME_CHASSIS : 0U));
        dbg_vision.nav_cmd_vx      = (spin_cmd.have_seq != 0U) ? spin_cmd.vx_gimbal_mps : nav_cmd.vx_mps;
        dbg_vision.nav_cmd_vy      = (spin_cmd.have_seq != 0U) ? spin_cmd.vy_gimbal_mps : nav_cmd.vy_mps;
        dbg_vision.nav_cmd_wz      = (spin_cmd.have_seq != 0U) ? spin_cmd.chassis_rate_rads : nav_cmd.wz_rads;

        if (now - last_yaw_request >= CHASSIS_YAW_QUERY_MS)
        {
            ChassisLink_RequestYaw();
            last_yaw_request = now;
        }
        process_debug_actions(&state, now, world_yaw_rad);
        if (watchdog_ready)
        {
            const bool lqr_heading_ok = imu_online && yaw_online && s_yaw_heading.initialized;
            control_cycle(&state, now, tick - previous_tick,
                          world_yaw_rad, world_gyro_z_rads, world_pitch_rad, enc_pitch_rad,
                          imu_online, lqr_heading_ok, &pitch_fb, vcmd, nav_cmd, spin_cmd,
                          yaw_online, &yaw_fb);
            LL_IWDG_ReloadCounter(IWDG1);
        }
        else
        {
            s_robot_mode = DEBUG_ROBOT_MODE_HL_SAFE;
            s_v2.state = V2_STATE_ESTOP;
            s_v2.active_mode = RM_SPIN_MODE_STOP;
            s_v2.chassis_spin_active = false;
            s_v2.faults |= RM_SPIN_FAULT_ESTOP;
            MotorPower_Cut();
            stop_all_motion(now);
        }
        update_telemetry_and_publish(&state, now, &imu, imu_online, &yaw_fb, yaw_online,
                                     &pitch_fb, &vcmd, world_yaw_rad, world_gyro_z_rads,
                                     world_pitch_rad, enc_pitch_rad, world_roll_rad);
        dbg_vision.spin_faults = s_v2.faults;
        dbg_vision.spin_mode = s_v2.active_mode;
        dbg_vision.spin_echo_seq = spin_cmd.echo_seq;

        /* Update DM-MC02 onboard WS2812 RGB LED (PA7 / SPI6_MOSI) at 50 Hz */
        {
            Ws2812Status_t led_st = LED_STATUS_ESTOP;
            ChassisRemote_t rc_led;
            const uint16_t non_rc_faults = (uint16_t)(s_v2.faults &
                (uint16_t)(~(RM_SPIN_FAULT_RC_OFFLINE | RM_SPIN_FAULT_ESTOP)));

            ChassisLink_GetRemote(&rc_led);
            if (!watchdog_ready || (s_v2.faults & RM_SPIN_FAULT_ESTOP) != 0U)
            {
                led_st = LED_STATUS_ESTOP;
            }
            else if (rc_led.online == 0U)
            {
                led_st = LED_STATUS_RC_OFFLINE;
            }
            else if (non_rc_faults != 0U)
            {
                led_st = LED_STATUS_FAULT;
            }
            else if (s_robot_mode == DEBUG_ROBOT_MODE_VISION)
            {
                led_st = (dbg_vision.track_active != 0U) ? LED_STATUS_VISION_TRACK
                                                         : LED_STATUS_VISION_IDLE;
            }
            else if (s_robot_mode == DEBUG_ROBOT_MODE_SPINTOP)
            {
                led_st = LED_STATUS_MANUAL_SPINTOP;
            }
            else if (s_robot_mode == DEBUG_ROBOT_MODE_NORMAL_IMU)
            {
                led_st = LED_STATUS_MANUAL_NORMAL;
            }
            else if (s_robot_mode == DEBUG_ROBOT_MODE_RADAR_NAV)
            {
                if (s_v2.chassis_spin_active ||
                    (spin_cmd.have_seq == 0U && dbg_vision.nav_active != 0U && nav_cmd.spintop != 0U))
                {
                    led_st = LED_STATUS_NAV_SPINTOP;
                }
                else if (s_v2.state == V2_STATE_PATROL)
                {
                    led_st = LED_STATUS_NAV_PATROL;
                }
                else if (s_v2.state == V2_STATE_HOLD ||
                         (spin_cmd.have_seq == 0U && dbg_vision.nav_active != 0U))
                {
                    led_st = LED_STATUS_NAV_HOLD;
                }
                else
                {
                    led_st = LED_STATUS_NAV_STANDBY;
                }
            }
            Ws2812Led_UpdateStatus(now, led_st);
        }

#if VISION_USB_PROTOCOL_ENABLE
        /* Same-cycle dual feedback: 0x84 @ 250 Hz (4 ms) + 0x83 @ 100 Hz (10 ms),
           packed in one USB HS bulk packet when co-scheduled to prevent USBD_BUSY drops. */
        {
            const bool due_spin = (now - last_spin_tx >= RADAR_SPIN_TX_PERIOD_MS);
            const bool due_nav = (now - last_nav_tx >= RADAR_NAV_TX_PERIOD_MS);
            const bool due_vision = (s_robot_mode == DEBUG_ROBOT_MODE_VISION) &&
                                    (now - last_vision_tx >= VISION_TX_PERIOD_MS);

            if (due_spin || due_nav)
            {
                rm_spin_state_t sstate;
                rm_chassis_state_payload_t cstate;
                const uint32_t sample_us = get_time_us();
                const rm_spin_state_t *spin_ptr = NULL;
                const rm_chassis_state_payload_t *nav_ptr = NULL;

                if (due_spin)
                {
                    sstate.version = RM_SPIN_PROTO_VERSION;
                    sstate.caps = RM_SPIN_CAPS_SUPPORTED;
                    sstate.mode = s_v2.active_mode;
                    sstate.echo_seq = spin_cmd.echo_seq;
                    sstate.mcu_time_us = sample_us;
                    sstate.theta_rel_rad = s_yaw_heading.initialized ? s_yaw_heading.heading_rad : 0.0f;
                    sstate.omega_rel_rads = yaw_online ? ((float)CHASSIS_YAW_SIGN * yaw_fb.velocity_rads) : 0.0f;
                    sstate.gimbal_w_rads = imu_online ? world_gyro_z_rads : 0.0f;
                    sstate.chassis_w_rads = s_ch_lqr.omega_ch_rads;
                    sstate.faults = s_v2.faults;
                    spin_ptr = &sstate;
                    last_spin_tx = now;
                }
                if (due_nav)
                {
                    ChassisRemote_t rc_snap;
                    const bool wheels_ok = (s_debug_frame.motor[0].online != 0U &&
                                            s_debug_frame.motor[1].online != 0U &&
                                            s_debug_frame.motor[2].online != 0U &&
                                            s_debug_frame.motor[3].online != 0U);
                    const bool in_spintop = (s_robot_mode == DEBUG_ROBOT_MODE_SPINTOP) ||
                                            (s_robot_mode == DEBUG_ROBOT_MODE_RADAR_NAV &&
                                             ((s_v2.chassis_spin_active) ||
                                              (spin_cmd.have_seq == 0U && dbg_vision.nav_active != 0U &&
                                               nav_cmd.spintop != 0U)));

                    ChassisLink_GetRemote(&rc_snap);
                    cstate.mcu_time_ms = now;
                    cstate.vx_mps = s_odom.forward_mps;
                    cstate.vy_mps = -s_odom.right_mps; /* ROS REP 103: left positive */
                    cstate.wz_rads = s_ch_lqr.omega_ch_rads;
                    cstate.odom_x_m = s_odom.x_m;
                    cstate.odom_y_m = -s_odom.y_m;     /* ROS REP 103: left positive */
                    cstate.chassis_yaw_rad = s_ch_lqr.ch_yaw_rad;
                    cstate.gimbal_rel_yaw_rad = s_yaw_heading.initialized ? s_yaw_heading.heading_rad : 0.0f;
                    cstate.robot_mode = s_robot_mode;
                    cstate.status_flags = (uint8_t)(
                        ((s_robot_mode == DEBUG_ROBOT_MODE_RADAR_NAV) ? RM_CHASSIS_STATUS_NAV_MODE : 0U) |
                        ((dbg_vision.nav_active != 0U) ? RM_CHASSIS_STATUS_NAV_ACTIVE : 0U) |
                        (in_spintop ? RM_CHASSIS_STATUS_SPINTOP : 0U) |
                        (imu_online ? RM_CHASSIS_STATUS_IMU_ONLINE : 0U) |
                        ((yaw_online && wheels_ok) ? RM_CHASSIS_STATUS_CAN_OK : 0U) |
                        ((rc_snap.online != 0U) ? RM_CHASSIS_STATUS_RC_ONLINE : 0U));
                    nav_ptr = &cstate;
                    last_nav_tx = now;
                }
                (void)VisionLink_SendSpinAndChassis(spin_ptr, nav_ptr);
            }
            else if (due_vision)
            {
                (void)VisionLink_SendState(world_yaw_rad, world_pitch_rad, world_roll_rad, now);
                last_vision_tx = now;
            }
        }
#endif
        previous_tick = tick;
        deadline += CONTROL_PERIOD_MS;
        if (osDelayUntil(deadline) != osOK)
        {
            deadline = osKernelGetTickCount();
            (void)osDelay(CONTROL_PERIOD_MS);
            deadline += CONTROL_PERIOD_MS;
        }
    }
}
