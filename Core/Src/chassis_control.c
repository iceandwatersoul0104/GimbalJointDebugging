#include <stdbool.h>
#include <math.h>
#include "chassis_config.h"
#include "chassis_control.h"
#include "chassis_link.h"
#include "cmsis_os.h"
#include "ctrl.h"
#include "imu_serial.h"
#include "main.h"
#include "motor_interlock.h"
#include "motor_power.h"
#include "pitch_motor.h"
#include "stm32h7xx_ll_iwdg.h"
#include "vision_config.h"
#include "vision_link.h"

#define WHEEL_COUNT 4U
#define C620_FEEDBACK_BASE 0x200U
#define ENCODER_COUNTS 8192U
#define DM_POSITION_RADIANS_PER_COUNT (2.0f * CHASSIS_YAW_POSITION_MAX_RAD / 65535.0f)
#define CONTROL_PERIOD_MS 1U
#define CONTROL_DT (0.001f * CONTROL_PERIOD_MS)
#define WATCHDOG_RELOAD 999U /* (999 + 1) * 4 / nominal 32 kHz = 125 ms. */
#define CAMERA_YAW_ACTIVE (CHASSIS_CAMERA_YAW_ENABLE && !CHASSIS_PI_TUNING_ENABLE)
#define PI_F 3.14159265f
#define TWO_PI_F 6.28318531f
#define DEG_TO_RAD_F (PI_F / 180.0f)
#define COUNTS_PER_RAD_F (8192.0f / TWO_PI_F)

typedef struct
{
    uint8_t node;
    float forward;
    float left;
    float turn;
} WheelConfig_t;

typedef enum
{
    DRIVE_WAIT_STOP,
    DRIVE_WAIT_NEUTRAL,
    DRIVE_READY,
    DRIVE_ACTIVE,
    DRIVE_BRAKING
} DrivePhase_t;

typedef struct
{
    DrivePhase_t phase;
    uint32_t brake_started;
    MotorInterlock_t motor_interlock;
    uint32_t arm_vision_rx_count;
} DriveState_t;

enum
{
    DRIVE_OK,
    DRIVE_REMOTE_LOST,
    DRIVE_FEEDBACK_LOST,
    DRIVE_TX_FAILED,
    DRIVE_CONTROL_LATE,
    DRIVE_WATCHDOG_FAILED,
    DRIVE_VISION_INPUT_LOST,
    DRIVE_ARMING_ABORTED,
    DRIVE_STALL_BASE = 0x10,
    DRIVE_TUNING_ABORTED = 0x20,
    DRIVE_TUNING_OVERSPEED,
    DRIVE_TUNING_REQUEST_CHANGED
};

static const WheelConfig_t s_wheels[WHEEL_COUNT] = CHASSIS_WHEEL_MAP;
static pid_t s_wheel_pid[WHEEL_COUNT];
static pid_t s_pitch_pid;
static bool s_pitch_hold_valid;
static bool s_pitch_standby_active;
static float s_pitch_hold_rad;
static float s_wheel_target[WHEEL_COUNT];
#if VISION_SELF_TEST_MOVE_ENABLE
static struct
{
    bool  active;
    bool  tripped;
    float start_yaw_rad;
    float start_pitch_rad;
    float yaw_offset_rad;
    float pitch_offset_rad;
} s_self_test;
#endif
static struct
{
    uint32_t since;
    bool active;
} s_stall[WHEEL_COUNT];

/* Most recent forced stop, retained through rearming for diagnostics. */
volatile uint8_t dbg_chassis_stop_reason;

#if CHASSIS_PI_TUNING_ENABLE
#define TUNE_DURATION_MS 2500U
#define TUNE_SAMPLE_MS 10U
#define TUNE_SAMPLES (TUNE_DURATION_MS / TUNE_SAMPLE_MS + 1U)
#define TUNE_SPEED_RPM 600.0f
#define TUNE_MAX_RPM 900.0f
#define TUNE_STILL_RPM 25.0f
#define TUNE_STILL_MS 250U

enum { TUNE_IDLE, TUNE_RUNNING, TUNE_DONE, TUNE_ABORTED, TUNE_INVALID };

/* SWD writes gains first and publishes request_id last. Each ID is used once. */
volatile struct
{
    uint32_t request_id;
    float kp;
    float ki;
    uint32_t accepted_id;
    uint32_t status;
    uint32_t sample_count;
    uint32_t ready;
} dbg_pi_tune;

volatile struct
{
    uint32_t elapsed_ms;
    int16_t target[WHEEL_COUNT];
    int16_t speed[WHEEL_COUNT];
    int16_t current[WHEEL_COUNT];
} dbg_pi_tune_samples[TUNE_SAMPLES];

static uint32_t s_tune_started;
static uint32_t s_tune_still_since;
static bool s_tune_still;

static void cancel_tuning(void)
{
    dbg_pi_tune.ready = 0U;
    s_tune_still = false;
    if (dbg_pi_tune.status == TUNE_RUNNING || dbg_pi_tune.request_id != dbg_pi_tune.accepted_id)
    {
        dbg_pi_tune.accepted_id = dbg_pi_tune.request_id;
        dbg_pi_tune.status = TUNE_ABORTED;
    }
}
#endif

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
    s_pitch_hold_valid = false;
    s_pitch_standby_active = false;
    dbg_vision.pitch_cmd_out = 0;
    (void)PitchMotor_SendCommand(0, 1U);
}

#if CAMERA_YAW_ACTIVE
#define CAMERA_YAW_COMMAND_MS 10U
#define CAMERA_YAW_ENABLE_TIMEOUT_MS 150U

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
    float home;
    float target;
    bool home_valid;
    bool moving;
    bool blocked;
    bool disable_queued;
} s_camera_yaw;

static void stop_camera_yaw(uint32_t now)
{
    ChassisYawFeedback_t yaw;
    const bool feedback_ok = ChassisLink_GetYaw(&yaw) != 0U;

    s_camera_yaw.moving = false;
    if (s_camera_yaw.phase == CAMERA_YAW_OFF && feedback_ok && yaw.status == 0U)
    {
        return;
    }
    if (s_camera_yaw.phase != CAMERA_YAW_STOPPING)
    {
        s_camera_yaw.phase = CAMERA_YAW_STOPPING;
        s_camera_yaw.disable_queued = false;
    }
    else if (s_camera_yaw.disable_queued && ChassisLink_CameraYawTxComplete() != 0U &&
             feedback_ok && yaw.status == 0U)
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

static void camera_yaw_cycle(uint32_t now, float pan)
{
    ChassisYawFeedback_t yaw;
    float lower, upper, angle, target;
    const bool moving = pan != 0.0f;
    const float travel = CHASSIS_CAMERA_YAW_TRAVEL_RAD / DM_POSITION_RADIANS_PER_COUNT;
    const float lead = CHASSIS_CAMERA_YAW_LEAD_RAD / DM_POSITION_RADIANS_PER_COUNT;
    const float step = CHASSIS_CAMERA_YAW_SPEED_RAD_S * (0.001f * CAMERA_YAW_COMMAND_MS) /
                       DM_POSITION_RADIANS_PER_COUNT;

    if (s_camera_yaw.blocked || s_camera_yaw.phase == CAMERA_YAW_STOPPING)
    {
        stop_camera_yaw(now);
        return;
    }
    if (ChassisLink_CameraYawReady(now) == 0U || ChassisLink_GetYaw(&yaw) == 0U || yaw.status > 1U)
    {
        s_camera_yaw.blocked = s_camera_yaw.phase != CAMERA_YAW_OFF || moving;
        stop_camera_yaw(now);
        return;
    }

    angle = yaw.position_raw;
    if (!s_camera_yaw.home_valid && yaw.status == 0U)
    {
        s_camera_yaw.home = angle;
        s_camera_yaw.home_valid = true;
    }

    if (s_camera_yaw.phase == CAMERA_YAW_OFF)
    {
        if (yaw.status == 1U)
        {
            stop_camera_yaw(now);
        }
        else if (moving && fabsf(angle - s_camera_yaw.home) <= travel &&
                 ChassisLink_SendCameraYawPosition(yaw.position_raw) != 0U)
        {
            s_camera_yaw.target = angle;
            s_camera_yaw.last_tx = now;
            s_camera_yaw.phase = CAMERA_YAW_PREPARED;
        }
        return;
    }
    if (s_camera_yaw.phase == CAMERA_YAW_PREPARED)
    {
        /* Wait for the current-angle command to go out before arming. */
        if (!moving || yaw.status == 1U)
        {
            stop_camera_yaw(now);
        }
        else if (fabsf(angle - s_camera_yaw.target) > lead ||
                 now - s_camera_yaw.last_tx >= CAMERA_YAW_ENABLE_TIMEOUT_MS)
        {
            stop_camera_yaw(now);
        }
        else if (now - s_camera_yaw.last_tx >= CAMERA_YAW_COMMAND_MS &&
                 ChassisLink_CameraYawTxComplete() != 0U &&
                 ChassisLink_SetCameraYawEnabled(1U) != 0U)
        {
            s_camera_yaw.last_tx = now;
            s_camera_yaw.phase = CAMERA_YAW_STARTING;
        }
        return;
    }
    if (s_camera_yaw.phase == CAMERA_YAW_STARTING)
    {
        if (!moving)
        {
            stop_camera_yaw(now);
        }
        else if (yaw.status == 1U)
        {
            s_camera_yaw.phase = CAMERA_YAW_HOLDING;
        }
        else if (now - s_camera_yaw.last_tx >= CAMERA_YAW_ENABLE_TIMEOUT_MS)
        {
            s_camera_yaw.blocked = true;
            stop_camera_yaw(now);
        }
        return;
    }

    lower = fmaxf(fmaxf(s_camera_yaw.home - travel, angle - lead), 0.0f);
    upper = fminf(fminf(s_camera_yaw.home + travel, angle + lead), 65535.0f);
    if (yaw.status != 1U || lower > upper)
    {
        if (yaw.status > 1U)
        {
            s_camera_yaw.blocked = true;
        }
        stop_camera_yaw(now);
        return;
    }
    if (now - s_camera_yaw.last_tx < CAMERA_YAW_COMMAND_MS && (moving || !s_camera_yaw.moving))
    {
        return;
    }

    target = moving ? s_camera_yaw.target + pan * step :
                      (s_camera_yaw.moving ? angle : s_camera_yaw.target);
    target = fminf(fmaxf(target, lower), upper);
    if (ChassisLink_SendCameraYawPosition((uint16_t)target) != 0U)
    {
        s_camera_yaw.target = target;
        s_camera_yaw.last_tx = now;
        s_camera_yaw.moving = moving;
    }
}

#if VISION_TRACK_MOTOR_ENABLE
static void vision_yaw_cycle(uint32_t now, float world_yaw_rad, float target_yaw_rad, bool tracking)
{
    ChassisYawFeedback_t yaw;
    float lower, upper, angle, desired, delta_counts, diff, target;
    const float lead = VISION_YAW_LEAD_RAD / DM_POSITION_RADIANS_PER_COUNT;
    const float max_step = VISION_YAW_MAX_SPEED_RAD_S * (0.001f * CAMERA_YAW_COMMAND_MS) /
                           DM_POSITION_RADIANS_PER_COUNT;

    if (s_camera_yaw.blocked || s_camera_yaw.phase == CAMERA_YAW_STOPPING)
    {
        stop_camera_yaw(now);
        return;
    }
    if (ChassisLink_GetYaw(&yaw) == 0U || ChassisLink_CameraYawReady(now) == 0U)
    {
        /* Transient CAN1 hiccup: safely disable without permanently latching blocked. */
        stop_camera_yaw(now);
        return;
    }
    if (yaw.status > 1U)
    {
        /* Hardware fault reported by DM motor (status 8..14): latch until HL reset. */
        s_camera_yaw.blocked = true;
        stop_camera_yaw(now);
        return;
    }

    angle = (float)yaw.position_raw;
    if (s_camera_yaw.phase == CAMERA_YAW_OFF)
    {
        if (yaw.status == 1U)
        {
            stop_camera_yaw(now);
        }
        else if (tracking &&
                 ChassisLink_SendCameraYawPosition(yaw.position_raw) != 0U)
        {
            s_camera_yaw.home = angle;
            s_camera_yaw.home_valid = true;
            s_camera_yaw.target = angle;
            s_camera_yaw.last_tx = now;
            s_camera_yaw.phase = CAMERA_YAW_PREPARED;
        }
        return;
    }
    if (s_camera_yaw.phase == CAMERA_YAW_PREPARED)
    {
        if (!tracking || yaw.status == 1U)
        {
            stop_camera_yaw(now);
        }
        else if (fabsf(angle - s_camera_yaw.target) > lead ||
                 now - s_camera_yaw.last_tx >= CAMERA_YAW_ENABLE_TIMEOUT_MS)
        {
            stop_camera_yaw(now);
        }
        else if (now - s_camera_yaw.last_tx >= CAMERA_YAW_COMMAND_MS &&
                 ChassisLink_CameraYawTxComplete() != 0U &&
                 ChassisLink_SetCameraYawEnabled(1U) != 0U)
        {
            s_camera_yaw.last_tx = now;
            s_camera_yaw.phase = CAMERA_YAW_STARTING;
        }
        return;
    }
    if (s_camera_yaw.phase == CAMERA_YAW_STARTING)
    {
        if (!tracking)
        {
            stop_camera_yaw(now);
        }
        else if (yaw.status == 1U)
        {
            s_camera_yaw.phase = CAMERA_YAW_HOLDING;
        }
        else if (now - s_camera_yaw.last_tx >= CAMERA_YAW_ENABLE_TIMEOUT_MS)
        {
            stop_camera_yaw(now);
        }
        return;
    }

    lower = fmaxf(angle - lead, 0.0f);
    upper = fminf(angle + lead, 65535.0f);
    if (yaw.status != 1U || lower > upper)
    {
        if (yaw.status > 1U)
        {
            s_camera_yaw.blocked = true;
        }
        stop_camera_yaw(now);
        return;
    }
    if (now - s_camera_yaw.last_tx < CAMERA_YAW_COMMAND_MS)
    {
        return;
    }

    if (tracking)
    {
        delta_counts = (VISION_YAW_RAW_PER_LEFT_SIGN * wrap_pi(target_yaw_rad - world_yaw_rad)) /
                       DM_POSITION_RADIANS_PER_COUNT;
        desired = angle + delta_counts;
        diff = desired - s_camera_yaw.target;
        if (diff > max_step)
        {
            diff = max_step;
        }
        else if (diff < -max_step)
        {
            diff = -max_step;
        }
        target = s_camera_yaw.target + diff;
    }
    else
    {
        /* Hold current position safely when target is lost in OFF mode. */
        target = s_camera_yaw.moving ? angle : s_camera_yaw.target;
    }

    target = fminf(fmaxf(target, lower), upper);
    if (ChassisLink_SendCameraYawPosition((uint16_t)target) != 0U)
    {
        s_camera_yaw.target = target;
        s_camera_yaw.last_tx = now;
        s_camera_yaw.moving = tracking;
        dbg_vision.yaw_target_raw = (uint16_t)target;
    }
}
#endif
#endif

static void vision_track_cycle(uint32_t now, float world_yaw_rad, float world_pitch_rad,
                               bool imu_online, const PitchMotorFeedback_t *pitch_fb,
                               VisionCommand_t cmd)
{
    dbg_vision.rx_online = cmd.online;
    dbg_vision.rx_tracking = cmd.tracking;
    dbg_vision.cmd_yaw_rad = cmd.yaw;
    dbg_vision.cmd_pitch_rad = cmd.pitch;

#if VISION_TRACK_MOTOR_ENABLE
    {
        float cmd_yaw = cmd.yaw;
        float cmd_pitch = cmd.pitch;
        bool track_ok = (cmd.online != 0U) && (cmd.tracking != 0U) &&
                        imu_online && (pitch_fb != NULL) && (pitch_fb->online != 0U);

#if VISION_SELF_TEST_MOVE_ENABLE
        if (s_self_test.tripped)
        {
            dbg_vision.track_active = 0U;
#if CAMERA_YAW_ACTIVE
            stop_camera_yaw(now);
#endif
            stop_pitch_motor();
            return;
        }
        track_ok = imu_online && (pitch_fb != NULL) && (pitch_fb->online != 0U);
        if (track_ok)
        {
            const float yaw_step = VISION_SELF_TEST_YAW_SPEED_RAD_S * CONTROL_DT;
            const float pitch_step = VISION_SELF_TEST_PITCH_SPEED_RAD_S * CONTROL_DT;

            if (!s_self_test.active)
            {
                s_self_test.active = true;
                s_self_test.start_yaw_rad = world_yaw_rad;
                s_self_test.start_pitch_rad = world_pitch_rad;
                s_self_test.yaw_offset_rad = 0.0f;
                s_self_test.pitch_offset_rad = 0.0f;
            }
            if (s_self_test.yaw_offset_rad < VISION_SELF_TEST_YAW_DELTA_RAD)
            {
                s_self_test.yaw_offset_rad = fminf(s_self_test.yaw_offset_rad + yaw_step,
                                                   VISION_SELF_TEST_YAW_DELTA_RAD);
            }
            else if (s_self_test.yaw_offset_rad > VISION_SELF_TEST_YAW_DELTA_RAD)
            {
                s_self_test.yaw_offset_rad = fmaxf(s_self_test.yaw_offset_rad - yaw_step,
                                                   VISION_SELF_TEST_YAW_DELTA_RAD);
            }
            if (s_self_test.pitch_offset_rad < VISION_SELF_TEST_PITCH_DELTA_RAD)
            {
                s_self_test.pitch_offset_rad = fminf(s_self_test.pitch_offset_rad + pitch_step,
                                                     VISION_SELF_TEST_PITCH_DELTA_RAD);
            }
            else if (s_self_test.pitch_offset_rad > VISION_SELF_TEST_PITCH_DELTA_RAD)
            {
                s_self_test.pitch_offset_rad = fmaxf(s_self_test.pitch_offset_rad - pitch_step,
                                                     VISION_SELF_TEST_PITCH_DELTA_RAD);
            }
            cmd_yaw = wrap_pi(s_self_test.start_yaw_rad + s_self_test.yaw_offset_rad);
            cmd_pitch = s_self_test.start_pitch_rad + s_self_test.pitch_offset_rad;
            dbg_vision.cmd_yaw_rad = cmd_yaw;
            dbg_vision.cmd_pitch_rad = cmd_pitch;
        }
#endif
        dbg_vision.track_active = track_ok ? 1U : 0U;

#if CAMERA_YAW_ACTIVE
        vision_yaw_cycle(now, world_yaw_rad, cmd_yaw, track_ok);
#else
        (void)world_yaw_rad;
#endif

        if (imu_online && (pitch_fb != NULL) && (pitch_fb->online != 0U))
        {
            float target_pitch;
            float err_rad;
            const float dir_sign = VISION_PITCH_MOTOR_SIGN * VISION_PITCH_ENC_SIGN;
            float err_counts;
            const float measured_rate = VISION_PITCH_MOTOR_SIGN *
                                        ((float)pitch_fb->speed_rpm * (8192.0f / 60.0f));
            const float gravity_ff = dir_sign * VISION_PITCH_GRAVITY_FF * cosf(world_pitch_rad);
            float out;

            if (track_ok)
            {
                target_pitch = fminf(fmaxf(cmd_pitch, VISION_PITCH_MIN_RAD),
                                     VISION_PITCH_MAX_RAD);
                s_pitch_hold_rad = target_pitch;
                s_pitch_hold_valid = true;
                s_pitch_standby_active = false;
            }
            else if (s_pitch_hold_valid)
            {
                /* Target lost / heartbeat idle in OFF mode: hold last valid pitch smoothly. */
                target_pitch = s_pitch_hold_rad;
            }
            else
            {
                /* Entered OFF mode before any target lock: smoothly lift from drooped pose to level standby. */
                const float standby_step = VISION_PITCH_STANDBY_SLEW_RAD_S * CONTROL_DT;
                const float standby_goal = fminf(fmaxf(VISION_PITCH_STANDBY_RAD, VISION_PITCH_MIN_RAD),
                                                 VISION_PITCH_MAX_RAD);
                if (!s_pitch_standby_active)
                {
                    s_pitch_hold_rad = fminf(fmaxf(world_pitch_rad, VISION_PITCH_MIN_RAD),
                                             VISION_PITCH_MAX_RAD);
                    s_pitch_standby_active = true;
                }
                if (s_pitch_hold_rad < standby_goal)
                {
                    s_pitch_hold_rad = fminf(s_pitch_hold_rad + standby_step, standby_goal);
                }
                else if (s_pitch_hold_rad > standby_goal)
                {
                    s_pitch_hold_rad = fmaxf(s_pitch_hold_rad - standby_step, standby_goal);
                }
                target_pitch = s_pitch_hold_rad;
            }

            err_rad = target_pitch - world_pitch_rad;
            err_counts = dir_sign * (err_rad * COUNTS_PER_RAD_F);

#if VISION_SELF_TEST_MOVE_ENABLE
            /* Trip immediately if pitch diverges past ~40 deg (e.g. inverted sign or jam). */
            if (fabsf(err_rad) > 0.70f)
            {
                s_self_test.tripped = true;
                dbg_vision.track_active = 0U;
#if CAMERA_YAW_ACTIVE
                stop_camera_yaw(now);
#endif
                stop_pitch_motor();
                return;
            }
#endif
            if (fabsf(err_counts) < VISION_PITCH_DEADBAND_COUNTS)
            {
                err_counts = 0.0f;
            }
            out = PID_UpdateWithFeedforward(&s_pitch_pid, err_counts, measured_rate, CONTROL_DT,
                                            gravity_ff, VISION_PITCH_SLEW_PER_S,
                                            VISION_PITCH_SLEW_PER_S);

            /* Prevent driving further past soft mechanical limits. */
            if ((world_pitch_rad >= VISION_PITCH_MAX_RAD && (out * dir_sign) > 0.0f) ||
                (world_pitch_rad <= VISION_PITCH_MIN_RAD && (out * dir_sign) < 0.0f))
            {
                out = 0.0f;
                s_pitch_pid.output = 0.0f;
            }
            dbg_vision.pitch_cmd_out = (int16_t)out;
            (void)PitchMotor_SendCommand((int16_t)out, 0U);
        }
        else
        {
            stop_pitch_motor();
        }
    }
#else
    (void)world_yaw_rad;
    (void)world_pitch_rad;
    (void)imu_online;
    (void)pitch_fb;
    dbg_vision.track_active = 0U;
#if CAMERA_YAW_ACTIVE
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

static bool chassis_feedback(float *heading, int16_t speed[WHEEL_COUNT])
{
    ChassisCanFrame_t frame;
    ChassisYawFeedback_t yaw;
    const uint32_t now = HAL_GetTick();
    uint8_t i;
    int32_t angle;

    if (ChassisLink_CanBusOff() != 0U ||
        ChassisLink_GetYaw(&yaw) == 0U || yaw.status > 1U)
    {
        return false;
    }
    angle = (int32_t)yaw.position_raw - (int32_t)CHASSIS_YAW_FORWARD_RAW;
    *heading = (float)(angle * CHASSIS_YAW_SIGN) * DM_POSITION_RADIANS_PER_COUNT;

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        if (!motor_feedback(C620_FEEDBACK_BASE + s_wheels[i].node, now, &frame))
        {
            return false;
        }
        speed[i] = (int16_t)read_be16(&frame.data[2]);
    }
    return true;
}

static void mix_wheels(float heading, float forward, float left, float turn,
                       float target[WHEEL_COUNT])
{
    const float c = cosf(heading);
    const float s = sinf(heading);
    const float x = c * forward - s * left;
    const float y = s * forward + c * left;
    float scale = 1.0f;
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        const WheelConfig_t *wheel = &s_wheels[i];
        const float mixed = wheel->forward * x + wheel->left * y + wheel->turn * turn;
        target[i] = mixed;
        if (fabsf(mixed) > scale)
        {
            scale = fabsf(mixed);
        }
    }
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        target[i] *= CHASSIS_MAX_ROTOR_RPM / scale;
    }
}

static void stop_wheels(void)
{
    static const uint8_t zero_current[8] = {0};
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        PID_Reset(&s_wheel_pid[i]);
        s_wheel_target[i] = 0.0f;
        s_stall[i].active = false;
    }
    (void)ChassisLink_SendWheels(zero_current, 1U);
}

static void stop_gimbal(uint32_t now)
{
#if CAMERA_YAW_ACTIVE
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
#if VISION_SELF_TEST_MOVE_ENABLE
    s_self_test.active = false;
    s_self_test.tripped = false;
#endif
#if CHASSIS_PI_TUNING_ENABLE
    cancel_tuning();
#endif
    stop_wheels();
}

static void trip_drive(DriveState_t *state, uint8_t reason)
{
    MotorPower_Cut();
    if (state->motor_interlock.phase != MOTOR_LOCKED)
    {
        dbg_chassis_stop_reason = reason;
    }
    MotorInterlock_Lock(&state->motor_interlock);
    state->phase = DRIVE_WAIT_STOP;
    stop_all_motion(HAL_GetTick());
}

static void pack_current(uint8_t current[8], uint8_t node, float output)
{
    const uint8_t slot = 2U * (node - 1U);
    const uint16_t command = (uint16_t)(int16_t)output;
    current[slot] = (uint8_t)(command >> 8U);
    current[slot + 1U] = (uint8_t)command;
}

static void ramp_wheel_targets(const float desired[WHEEL_COUNT])
{
    const float max_step = CHASSIS_WHEEL_TARGET_SLEW_RPM_PER_S * CONTROL_DT;
    float largest_step = max_step;
    float fraction;
    uint8_t i;

    /* Use the same interpolation fraction for every wheel, including on reversals. */
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        const float step = fabsf(desired[i] - s_wheel_target[i]);
        if (step > largest_step)
        {
            largest_step = step;
        }
    }
    fraction = max_step / largest_step;
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        const float previous = s_wheel_target[i];
        const float next = previous + (desired[i] - previous) * fraction;
        if (previous != 0.0f && previous * next <= 0.0f)
        {
            s_wheel_pid[i].integ = 0.0f;
            s_stall[i].active = false;
        }
        s_wheel_target[i] = next;
    }
}

static bool wheel_stalled(uint8_t i, uint32_t now, float target, float speed, float current)
{
    if (fabsf(target) < CHASSIS_STALL_TARGET_RPM || fabsf(speed) > CHASSIS_STALL_SPEED_RPM ||
        fabsf(current) < CHASSIS_STALL_CURRENT || target * current <= 0.0f)
    {
        s_stall[i].active = false;
        return false;
    }
    if (!s_stall[i].active)
    {
        s_stall[i].active = true;
        s_stall[i].since = now;
    }
    return now - s_stall[i].since >= CHASSIS_STALL_TIMEOUT_MS;
}

static uint8_t drive_wheels(float heading, float forward, float left, float turn,
                            const int16_t speed[WHEEL_COUNT], uint32_t now)
{
    uint8_t current[8];
    float desired[WHEEL_COUNT];
    uint8_t i;

    mix_wheels(heading, forward, left, turn, desired);
    ramp_wheel_targets(desired);
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        const float measured = (float)speed[i];
        const float target = s_wheel_target[i];
        const float error = target - measured;
        const float magnitude = fabsf(target);
        const float feedforward_scale = (magnitude > CHASSIS_WHEEL_FEEDFORWARD_FULL_RPM) ?
            magnitude : CHASSIS_WHEEL_FEEDFORWARD_FULL_RPM;
        const float feedforward = CHASSIS_WHEEL_FEEDFORWARD_CURRENT * target /
                                  feedforward_scale;
        pid_t *pid = &s_wheel_pid[i];
        float output;

        output = PID_UpdateWithFeedforward(
            pid, error, 0.0f, CONTROL_DT, feedforward, CHASSIS_WHEEL_CURRENT_RISE_RATE,
            CHASSIS_WHEEL_CURRENT_RELEASE_RATE);

        /* Taper only accelerating current above the command range. Keep the
           integrator so the loop can resume without a new breakaway ramp. */
        if (measured * output > 0.0f && fabsf(measured) > CHASSIS_MAX_ROTOR_RPM)
        {
            const float remaining = CHASSIS_MAX_ROTOR_RPM +
                                    CHASSIS_WHEEL_OVERSPEED_MARGIN_RPM - fabsf(measured);
            const float limit = (remaining > 0.0f) ?
                CHASSIS_MAX_CURRENT * remaining / CHASSIS_WHEEL_OVERSPEED_MARGIN_RPM : 0.0f;
            if (fabsf(output) > limit)
            {
                output = (output > 0.0f) ? limit : -limit;
                pid->output = output;
            }
        }
        if (wheel_stalled(i, now, target, measured, output))
        {
            return DRIVE_STALL_BASE + s_wheels[i].node;
        }
        pack_current(current, s_wheels[i].node, output);
    }
    return ChassisLink_SendWheels(current, 0U) != 0U ? DRIVE_OK : DRIVE_TX_FAILED;
}

#if !CHASSIS_PI_TUNING_ENABLE
static uint8_t brake_wheels(DriveState_t *state, const int16_t speed[WHEEL_COUNT])
{
    uint8_t current[8];
    bool braking = false;
    uint8_t i;

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        const float measured = (float)speed[i];
        pid_t *pid = &s_wheel_pid[i];
        const float previous = measured * pid->output < 0.0f ? fabsf(pid->output) : 0.0f;
        const float magnitude = fmaxf(0.0f, fabsf(measured) - CHASSIS_BRAKE_END_RPM);
        const float limit = fminf(CHASSIS_BRAKE_MAX_CURRENT,
                                 previous + CHASSIS_BRAKE_CURRENT_RISE_RATE * CONTROL_DT);
        const float braking_current = fminf(limit, CHASSIS_BRAKE_KP * magnitude);

        PID_Reset(pid);
        pid->output = measured > 0.0f ? -braking_current : braking_current;
        s_wheel_target[i] = 0.0f;
        s_stall[i].active = false;
        pack_current(current, s_wheels[i].node, pid->output);
        braking |= braking_current > 0.0f;
    }
    if (!braking)
    {
        state->phase = DRIVE_READY;
        stop_wheels();
        return DRIVE_OK;
    }
    return ChassisLink_SendWheels(current, 0U) != 0U ? DRIVE_OK : DRIVE_TX_FAILED;
}
#endif

#if CHASSIS_PI_TUNING_ENABLE
static void save_tune_sample(uint32_t elapsed, const int16_t speed[WHEEL_COUNT])
{
    const uint32_t slot = dbg_pi_tune.sample_count;
    uint8_t i;

    if (slot >= TUNE_SAMPLES || elapsed < slot * TUNE_SAMPLE_MS)
    {
        return;
    }
    dbg_pi_tune_samples[slot].elapsed_ms = elapsed;
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        dbg_pi_tune_samples[slot].target[i] = (int16_t)s_wheel_target[i];
        dbg_pi_tune_samples[slot].speed[i] = speed[i];
        dbg_pi_tune_samples[slot].current[i] = (int16_t)s_wheel_pid[i].output;
    }
    dbg_pi_tune.sample_count = slot + 1U;
}

static void tuning_cycle(DriveState_t *state, const int16_t speeds[WHEEL_COUNT],
                         uint32_t now, float forward, float left, float turn)
{
    const bool running = dbg_pi_tune.status == TUNE_RUNNING;
    const bool held = forward >= (running ? 0.55f : 0.75f) &&
                      fabsf(left) <= 0.20f && fabsf(turn) <= 0.20f;
    float fastest = 0.0f;
    uint8_t i;
    uint32_t elapsed;
    uint8_t result;

    if (state->phase == DRIVE_WAIT_NEUTRAL && forward == 0.0f && left == 0.0f && turn == 0.0f)
    {
        state->phase = DRIVE_READY;
    }
    if (!held || state->phase != DRIVE_READY)
    {
        if (running)
        {
            trip_drive(state, DRIVE_TUNING_ABORTED);
        }
        else
        {
            cancel_tuning();
            stop_wheels();
        }
        return;
    }

    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        fastest = fmaxf(fastest, fabsf((float)speeds[i]));
    }
    if (running && fastest > TUNE_MAX_RPM)
    {
        trip_drive(state, DRIVE_TUNING_OVERSPEED);
        return;
    }
    if (running && dbg_pi_tune.request_id != dbg_pi_tune.accepted_id)
    {
        trip_drive(state, DRIVE_TUNING_REQUEST_CHANGED);
        return;
    }
    if (dbg_pi_tune.status != TUNE_RUNNING)
    {
        if (!s_tune_still || fastest > TUNE_STILL_RPM)
        {
            s_tune_still = fastest <= TUNE_STILL_RPM;
            s_tune_still_since = now;
        }
        dbg_pi_tune.ready = s_tune_still && now - s_tune_still_since >= TUNE_STILL_MS;
        if (dbg_pi_tune.ready == 0U || dbg_pi_tune.request_id == dbg_pi_tune.accepted_id)
        {
            stop_wheels();
            return;
        }

        dbg_pi_tune.accepted_id = dbg_pi_tune.request_id;
        dbg_pi_tune.ready = 0U;
        dbg_pi_tune.sample_count = 0U;
        s_tune_still = false;
        if (!(dbg_pi_tune.kp >= 1.0f && dbg_pi_tune.kp <= 3.0f &&
              dbg_pi_tune.ki >= 0.0f && dbg_pi_tune.ki <= 4.0f))
        {
            stop_wheels();
            dbg_pi_tune.status = TUNE_INVALID;
            return;
        }
        for (i = 0U; i < WHEEL_COUNT; ++i)
        {
            PID_Init(&s_wheel_pid[i], dbg_pi_tune.kp, dbg_pi_tune.ki, 0.0f,
                     CHASSIS_MAX_CURRENT, CHASSIS_WHEEL_I_LIMIT);
        }
        s_tune_started = now;
        dbg_pi_tune.status = TUNE_RUNNING;
    }

    elapsed = now - s_tune_started;
    save_tune_sample(elapsed, speeds);
    if (elapsed >= TUNE_DURATION_MS)
    {
        stop_wheels();
        dbg_pi_tune.status = TUNE_DONE;
        return;
    }
    result = drive_wheels(0.0f, TUNE_SPEED_RPM / CHASSIS_MAX_ROTOR_RPM, 0.0f, 0.0f, speeds, now);
    if (result != DRIVE_OK)
    {
        trip_drive(state, result);
    }
}
#endif

static void control_cycle(DriveState_t *state, uint32_t now, uint32_t interval,
                          float world_yaw_rad, float world_pitch_rad,
                          bool imu_online, const PitchMotorFeedback_t *pitch_fb,
                          VisionCommand_t cmd)
{
    ChassisRemote_t remote;
    uint8_t mode;
    float heading = 0.0f;
    int16_t speeds[WHEEL_COUNT] = {0};
    float forward, left, turn;
    MotorRequest_t request = MOTOR_REQUEST_INVALID;
    MotorInterlockPhase_t previous = state->motor_interlock.phase;
    MotorInterlockPhase_t permission;
    uint8_t reason = DRIVE_ARMING_ABORTED;
    bool neutral;
    bool inputs_ok = false;
    bool feedback_ok = false;
    uint8_t i;
#if CAMERA_YAW_ACTIVE
    float pan;
#endif
#if !CHASSIS_PI_TUNING_ENABLE
    uint8_t result = DRIVE_OK;
#endif

    if (interval >= CHASSIS_CONTROL_GAP_MS)
    {
        trip_drive(state, DRIVE_CONTROL_LATE);
        return;
    }
    ChassisLink_GetRemote(&remote);
    mode = (CHASSIS_MODE_SWITCH == 1U) ? remote.switch_high : remote.switch_low;
    if (remote.online == 0U)
    {
        trip_drive(state, DRIVE_REMOTE_LOST);
        return;
    }
    neutral = true;
    for (i = 0U; i < 4U; ++i)
    {
        neutral = neutral && stick_axis(remote.channels[i]) == 0.0f;
    }
    if (mode == VISION_REMOTE_SWITCH_HL)
    {
        MotorPower_Cut();
        (void)MotorInterlock_Step(&state->motor_interlock, now, MOTOR_REQUEST_HL,
                                  neutral, false, false);
#if CAMERA_YAW_ACTIVE
        s_camera_yaw.blocked = false;
#endif
        state->phase = DRIVE_WAIT_STOP;
        stop_all_motion(now);
        return;
    }
    if (mode == CHASSIS_REMOTE_SWITCH_MID)
    {
        request = MOTOR_REQUEST_CL;
        inputs_ok = ChassisLink_CanBusOff() == 0U;
        feedback_ok = chassis_feedback(&heading, speeds);
    }
#if VISION_TRACK_MOTOR_ENABLE && !VISION_SELF_TEST_MOVE_ENABLE && !CHASSIS_PI_TUNING_ENABLE
    else if (mode == VISION_REMOTE_SWITCH_OFF)
    {
        request = MOTOR_REQUEST_OFF;
        inputs_ok = cmd.online != 0U && imu_online &&
                    ChassisLink_CanBusOff() == 0U && PitchMotor_CanBusOff() == 0U;
        feedback_ok = pitch_fb->online != 0U;
        if (previous == MOTOR_WAIT_FEEDBACK)
        {
            feedback_ok = feedback_ok && cmd.valid_cnt != state->arm_vision_rx_count;
        }
#if CAMERA_YAW_ACTIVE
        {
            ChassisYawFeedback_t yaw;
            feedback_ok = feedback_ok && !s_camera_yaw.blocked &&
                          ChassisLink_GetYaw(&yaw) != 0U && yaw.status <= 1U &&
                          ChassisLink_CameraYawReady(now) != 0U;
        }
#endif
        if (!inputs_ok)
        {
            reason = DRIVE_VISION_INPUT_LOST;
        }
    }
#endif
#if CAMERA_YAW_ACTIVE
    if (previous == MOTOR_WAIT_FEEDBACK)
    {
        /* During power-up, require the yaw drive to have completed its stop. */
        feedback_ok = feedback_ok && s_camera_yaw.phase == CAMERA_YAW_OFF;
    }
#endif
    if (previous == MOTOR_RUNNING && state->motor_interlock.armed_mode == request &&
        !feedback_ok && (request == MOTOR_REQUEST_CL || inputs_ok))
    {
        reason = DRIVE_FEEDBACK_LOST;
    }
    permission = MotorInterlock_Step(&state->motor_interlock, now, request,
                                     neutral, inputs_ok, feedback_ok);
    if (permission == MOTOR_LOCKED)
    {
        MotorPower_Cut();
        if (previous != MOTOR_LOCKED)
        {
            dbg_chassis_stop_reason = reason;
        }
        state->phase = DRIVE_WAIT_STOP;
        stop_all_motion(now);
        return;
    }
    if (permission == MOTOR_WAIT_FEEDBACK)
    {
        stop_all_motion(now);
        if (previous == MOTOR_HL_ACKNOWLEDGED)
        {
            state->arm_vision_rx_count = cmd.valid_cnt;
            MotorPower_Enable();
        }
        return;
    }
    if (previous == MOTOR_WAIT_FEEDBACK)
    {
        state->phase = DRIVE_WAIT_NEUTRAL;
    }
    if (request == MOTOR_REQUEST_OFF)
    {
        stop_wheels();
        if (cmd.tracking != 0U)
        {
            vision_track_cycle(now, world_yaw_rad, world_pitch_rad, imu_online, pitch_fb, cmd);
        }
        else
        {
            stop_gimbal(now);
        }
        return;
    }
    dbg_vision.track_active = 0U;
    stop_pitch_motor();

    forward = CHASSIS_FORWARD_SIGN * stick_axis(remote.channels[CHASSIS_FORWARD_CHANNEL]);
    left = CHASSIS_LEFT_SIGN * stick_axis(remote.channels[CHASSIS_LEFT_CHANNEL]);
    turn = CHASSIS_TURN_SIGN * stick_axis(remote.channels[CHASSIS_TURN_CHANNEL]);
#if CAMERA_YAW_ACTIVE
    pan = CHASSIS_CAMERA_YAW_UP_SIGN * CHASSIS_YAW_SIGN *
          stick_axis(remote.channels[CHASSIS_CAMERA_YAW_CHANNEL]);
    if (state->phase == DRIVE_WAIT_NEUTRAL && pan != 0.0f)
    {
        stop_camera_yaw(now);
        stop_wheels();
        return;
    }
#endif
#if CHASSIS_PI_TUNING_ENABLE
    tuning_cycle(state, speeds, now, forward, left, turn);
#else
    if (forward == 0.0f && left == 0.0f && turn == 0.0f)
    {
        if (state->phase == DRIVE_ACTIVE)
        {
            state->phase = DRIVE_BRAKING;
            state->brake_started = now;
        }
        if (state->phase == DRIVE_BRAKING && now - state->brake_started < CHASSIS_BRAKE_TIMEOUT_MS)
        {
            result = brake_wheels(state, speeds);
        }
        else
        {
            state->phase = DRIVE_READY;
            stop_wheels();
        }
    }
    else if (state->phase >= DRIVE_READY)
    {
        state->phase = DRIVE_ACTIVE;
        result = drive_wheels(heading, forward, left, turn, speeds, now);
    }
    else
    {
        stop_wheels();
    }
    if (result != DRIVE_OK)
    {
        trip_drive(state, result);
    }
#if CAMERA_YAW_ACTIVE
    else if (state->phase >= DRIVE_READY)
    {
        camera_yaw_cycle(now, pan);
    }
#endif
#endif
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
    DriveState_t state = {
        .phase = DRIVE_WAIT_STOP,
        .motor_interlock = { .phase = MOTOR_LOCKED, .armed_mode = MOTOR_REQUEST_INVALID },
    };
    uint8_t i;

    (void)argument;
    if (configured && !watchdog_ready)
    {
        dbg_chassis_stop_reason = DRIVE_WATCHDOG_FAILED;
    }
    for (i = 0U; i < WHEEL_COUNT; ++i)
    {
        PID_Init(&s_wheel_pid[i], CHASSIS_WHEEL_KP, CHASSIS_WHEEL_KI, 0.0f,
                 CHASSIS_MAX_CURRENT, CHASSIS_WHEEL_I_LIMIT);
    }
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
        bool imu_online;
        bool yaw_online;
        float world_yaw_rad;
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

        /* Fuse world attitude in ROS REP 103 radians:
           yaw   = IMU world yaw (left positive)
           pitch = IMU base pitch + Pitch GM6020 relative encoder angle (down positive)
           roll  = IMU world roll (right-tilt positive) */
        world_yaw_rad = wrap_pi(VISION_IMU_YAW_SIGN * ((float)imu.yaw_mdeg * 0.001f * DEG_TO_RAD_F));
        enc_pitch_rad = (pitch_fb.frames != 0U)
            ? (VISION_PITCH_ENC_SIGN *
               wrap_pi((float)((int32_t)pitch_fb.angle - (int32_t)VISION_PITCH_LEVEL_ENC) /
                       COUNTS_PER_RAD_F))
            : 0.0f;
        world_pitch_rad = VISION_IMU_PITCH_SIGN * ((float)imu.pitch_mdeg * 0.001f * DEG_TO_RAD_F) +
                          enc_pitch_rad;
        world_roll_rad = wrap_pi(VISION_IMU_ROLL_SIGN * ((float)imu.roll_mdeg * 0.001f * DEG_TO_RAD_F));

        VisionLink_GetCommand(&vcmd);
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

#if VISION_USB_PROTOCOL_ENABLE
        if (now - last_vision_tx >= VISION_TX_PERIOD_MS)
        {
            (void)VisionLink_SendState(world_yaw_rad, world_pitch_rad, world_roll_rad, now);
            last_vision_tx = now;
        }
#endif

        if (now - last_yaw_request >= CHASSIS_YAW_QUERY_MS)
        {
            ChassisLink_RequestYaw();
            last_yaw_request = now;
        }
        if (watchdog_ready)
        {
            control_cycle(&state, now, tick - previous_tick,
                          world_yaw_rad, world_pitch_rad, imu_online, &pitch_fb, vcmd);
            LL_IWDG_ReloadCounter(IWDG1);
        }
        else
        {
            MotorPower_Cut();
            stop_all_motion(now);
        }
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
