#include <stdbool.h>
#include <math.h>
#include "chassis_config.h"
#include "chassis_control.h"
#include "chassis_link.h"
#include "cmsis_os.h"
#include "ctrl.h"
#include "main.h"
#include "stm32h7xx_ll_iwdg.h"

#define WHEEL_COUNT 4U
#define C620_FEEDBACK_BASE 0x200U
#define ENCODER_COUNTS 8192U
#define DM_POSITION_RADIANS_PER_COUNT (2.0f * CHASSIS_YAW_POSITION_MAX_RAD / 65535.0f)
#define CONTROL_PERIOD_MS 1U
#define CONTROL_DT (0.001f * CONTROL_PERIOD_MS)
#define WATCHDOG_RELOAD 999U /* (999 + 1) * 4 / nominal 32 kHz = 125 ms. */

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
} DriveState_t;

enum
{
    DRIVE_OK,
    DRIVE_REMOTE_LOST,
    DRIVE_FEEDBACK_LOST,
    DRIVE_TX_FAILED,
    DRIVE_CONTROL_LATE,
    DRIVE_WATCHDOG_FAILED,
    DRIVE_STALL_BASE = 0x10
};

static const WheelConfig_t s_wheels[WHEEL_COUNT] = CHASSIS_WHEEL_MAP;
static pid_t s_wheel_pid[WHEEL_COUNT];
static float s_wheel_target[WHEEL_COUNT];
static struct
{
    uint32_t since;
    bool active;
} s_stall[WHEEL_COUNT];

/* Most recent forced stop, retained through rearming for diagnostics. */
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

static void trip_drive(DriveState_t *state, uint8_t reason)
{
    if (state->phase != DRIVE_WAIT_STOP)
    {
        dbg_chassis_stop_reason = reason;
    }
    state->phase = DRIVE_WAIT_STOP;
    stop_wheels();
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

static void control_cycle(DriveState_t *state, uint32_t now, uint32_t interval)
{
    ChassisRemote_t remote;
    uint8_t mode;
    float heading;
    int16_t speeds[WHEEL_COUNT];
    float forward, left, turn;
    uint8_t result = DRIVE_OK;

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
    if (mode != CHASSIS_REMOTE_SWITCH_MID)
    {
        state->phase = DRIVE_WAIT_NEUTRAL;
        stop_wheels();
        return;
    }
    if (state->phase == DRIVE_WAIT_STOP)
    {
        stop_wheels();
        return;
    }
    if (!chassis_feedback(&heading, speeds))
    {
        trip_drive(state, DRIVE_FEEDBACK_LOST);
        return;
    }

    forward = CHASSIS_FORWARD_SIGN * stick_axis(remote.channels[CHASSIS_FORWARD_CHANNEL]);
    left = CHASSIS_LEFT_SIGN * stick_axis(remote.channels[CHASSIS_LEFT_CHANNEL]);
    turn = CHASSIS_TURN_SIGN * stick_axis(remote.channels[CHASSIS_TURN_CHANNEL]);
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
    DriveState_t state = {DRIVE_WAIT_STOP, 0U};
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

    for (;;)
    {
        uint32_t now;
        uint32_t tick;

        ChassisLink_PollCan();
        now = HAL_GetTick();
        tick = osKernelGetTickCount();
        if (now - last_yaw_request >= CHASSIS_YAW_QUERY_MS)
        {
            ChassisLink_RequestYaw();
            last_yaw_request = now;
        }
        if (watchdog_ready)
        {
            control_cycle(&state, now, tick - previous_tick);
            LL_IWDG_ReloadCounter(IWDG1);
        }
        else if (configured)
        {
            stop_wheels();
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
