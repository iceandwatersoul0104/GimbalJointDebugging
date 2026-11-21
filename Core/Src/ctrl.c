/**
 * @file ctrl.c
 * @brief Standalone gimbal bench position PID and diagnostic status.
 */

#include <math.h>
#include "ctrl.h"
#include "motor.h"
#include "cmsis_os.h"

/* The normal USB diagnostic build commands zero on every axis. */
#ifndef CTRL_ENABLE
#define CTRL_ENABLE 0
#endif

#define CTRL_BENCH_PITCH 0
#define CTRL_BENCH_YAW   1
#ifndef CTRL_BENCH_AXIS
#define CTRL_BENCH_AXIS CTRL_BENCH_PITCH
#endif
#if (CTRL_BENCH_AXIS != CTRL_BENCH_PITCH) && (CTRL_BENCH_AXIS != CTRL_BENCH_YAW)
#error CTRL_BENCH_AXIS must select Pitch (0) or Yaw (1)
#endif

#if CTRL_BENCH_AXIS == CTRL_BENCH_PITCH
#define CTRL_MOTOR       MOTOR_PITCH
#define CTRL_KP          12.0f
#define CTRL_KI          18.0f
#define CTRL_KD          0.16f
#define CTRL_INTEG_LIMIT 1050.0f
#else
#define CTRL_MOTOR       MOTOR_YAW
#define CTRL_KP          6.0f
#define CTRL_KI          14.0f
#define CTRL_KD          0.12f
#define CTRL_INTEG_LIMIT 900.0f
#endif

#define CTRL_PERIOD_TICKS     1U
#define CTRL_ONLINE_TIMEOUT   50U
#define CTRL_MAX_DT_TICKS     10U
#define CTRL_COUNTS           8192.0f
#define CTRL_RPM_TO_COUNTS_S  (CTRL_COUNTS / 60.0f)

#define CTRL_BENCH_AMP        60.0f
#define CTRL_OUT_MS           1000U
#define CTRL_RETURN_START_MS  1400U
#define CTRL_RETURN_END_MS    2600U
#define CTRL_REST_MS          1600U
#define CTRL_ACTIVE_MS        (CTRL_RETURN_END_MS + CTRL_REST_MS)

#define CTRL_OUT_LIMIT        2400.0f
#define CTRL_SLEW_PER_SECOND  2200.0f
#define CTRL_D_TAU_SECONDS    0.025f
#define CTRL_DEADBAND         6.0f
#define CTRL_ERR_TRIP         120.0f
#define CTRL_TRAVEL_TRIP      105.0f

static pid_t s_pid;
static uint16_t s_zero;
static uint32_t s_t0;
static uint8_t s_armed;
static uint8_t s_fault;
static uint8_t s_finished;
static volatile uint8_t s_status;

volatile uint32_t dbg_ctrl_loops;
volatile uint32_t dbg_ctrl_rx_pitch;
volatile uint32_t dbg_ctrl_rx_yaw;
volatile uint8_t dbg_ctrl_stage;

static float clamp(float value, float low, float high)
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

void PID_Init(pid_t *p, float kp, float ki, float kd,
              float out_limit, float integ_limit)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->out_limit = out_limit;
    p->integ_limit = integ_limit;
    PID_Reset(p);
}

void PID_Reset(pid_t *p)
{
    p->integ = 0.0f;
    p->d_state = 0.0f;
    p->output = 0.0f;
}

float PID_UpdateWithFeedforward(pid_t *p, float err, float measured_rate, float dt,
                                float feedforward, float rise_per_second,
                                float release_per_second)
{
    float step, release_step, low, high, base, next_i, next_output;

    if (!(dt > 0.0f))
    {
        return p->output;
    }

    /* Differentiate the measurement via encoder speed. Setpoint changes do
       not create derivative spikes. */
    p->d_state += (dt / (CTRL_D_TAU_SECONDS + dt)) * (measured_rate - p->d_state);
    base = feedforward + p->kp * err - p->kd * p->d_state;

    step = rise_per_second * dt;
    release_step = release_per_second * dt;
    low = p->output - step;
    high = p->output + step;
    /* Release existing output faster while respecting the rise limit in
       the opposite direction. */
    if (p->output > 0.0f)
    {
        low = clamp(p->output - release_step, -step, high);
    }
    else if (p->output < 0.0f)
    {
        high = clamp(p->output + release_step, low, step);
    }
    low = clamp(low, -p->out_limit, p->out_limit);
    high = clamp(high, -p->out_limit, p->out_limit);

    next_i = clamp(p->integ + p->ki * err * dt, -p->integ_limit, p->integ_limit);
    next_output = base + next_i;

    /* Retain integral changes that drive out of saturation. The available
       output includes both the hard clamp and the slew limit. */
    if ((next_output <= high || next_i <= p->integ) &&
        (next_output >= low || next_i >= p->integ))
    {
        p->integ = next_i;
    }

    p->output = clamp(base + p->integ, low, high);
    return p->output;
}

float PID_Update(pid_t *p, float err, float measured_rate, float dt)
{
    return PID_UpdateWithFeedforward(p, err, measured_rate, dt, 0.0f,
                                     CTRL_SLEW_PER_SECOND, CTRL_SLEW_PER_SECOND);
}

/* Only called with the difference of two single-turn encoder samples. */
static float relative_angle(uint16_t measured, uint16_t origin)
{
    float delta = (float)measured - (float)origin;

    if (delta > CTRL_COUNTS / 2.0f)
    {
        delta -= CTRL_COUNTS;
    }
    else if (delta < -CTRL_COUNTS / 2.0f)
    {
        delta += CTRL_COUNTS;
    }
    return delta;
}

static float smoothstep(float fraction)
{
    return fraction * fraction * (3.0f - 2.0f * fraction);
}

static float bench_target(uint32_t elapsed)
{
    if (elapsed < CTRL_OUT_MS)
    {
        return CTRL_BENCH_AMP * smoothstep((float)elapsed / CTRL_OUT_MS);
    }
    if (elapsed < CTRL_RETURN_START_MS)
    {
        return CTRL_BENCH_AMP;
    }
    if (elapsed < CTRL_RETURN_END_MS)
    {
        const float remaining = (float)(CTRL_RETURN_END_MS - elapsed);
        return CTRL_BENCH_AMP * smoothstep(remaining / (CTRL_RETURN_END_MS - CTRL_RETURN_START_MS));
    }
    return 0.0f;
}

static float position_error(float raw)
{
    /* Remove the deadband continuously so small errors cannot jump the output. */
    return raw - clamp(raw, -CTRL_DEADBAND, CTRL_DEADBAND);
}

void Ctrl_Init(void)
{
    PID_Init(&s_pid, CTRL_KP, CTRL_KI, CTRL_KD, CTRL_OUT_LIMIT, CTRL_INTEG_LIMIT);
    s_zero = 0U;
    s_t0 = 0U;
    s_armed = 0U;
    s_fault = 0U;
    s_finished = 0U;
    s_status = 0U;

    dbg_ctrl_loops = 0U;
    dbg_ctrl_rx_pitch = 0U;
    dbg_ctrl_rx_yaw = 0U;
    dbg_ctrl_stage = 0U;
}

uint8_t Ctrl_GetStatus(void)
{
    return s_status;
}

void Ctrl_Task(void *argument)
{
    const motor_feedback_t *pitch = Motor_Get(MOTOR_PITCH);
    const motor_feedback_t *yaw = Motor_Get(MOTOR_YAW);
    const motor_feedback_t *measured = Motor_Get(CTRL_MOTOR);
    uint32_t prev = osKernelGetTickCount();
    uint32_t next = prev;

    (void)argument;

    PID_Reset(&s_pid);
    dbg_ctrl_stage = 2U;

    for (;;)
    {
        const uint32_t now = osKernelGetTickCount();
        const uint32_t ticks = now - prev;
        const float dt = 0.001f * (float)((ticks > CTRL_MAX_DT_TICKS) ? CTRL_MAX_DT_TICKS : ticks);
        int16_t cmd[MOTOR_NUM] = {0};
        uint8_t status;
        uint8_t both_online;

        next += CTRL_PERIOD_TICKS;
        if ((int32_t)(now - next) >= 0)
        {
            next = now + CTRL_PERIOD_TICKS;
        }
        prev = now;

        Motor_RefreshOnline(CTRL_ONLINE_TIMEOUT);
        status = (pitch->online ? CTRL_STATUS_PITCH_ONLINE : 0U) |
                 (yaw->online ? CTRL_STATUS_YAW_ONLINE : 0U);
        both_online = pitch->online && yaw->online;

        if (!s_armed && !s_fault && !s_finished)
        {
            dbg_ctrl_loops++;
            dbg_ctrl_rx_pitch = pitch->rx_count;
            dbg_ctrl_rx_yaw = yaw->rx_count;
            if ((CTRL_ENABLE != 0) && both_online)
            {
                s_zero = measured->angle_raw;
                s_t0 = now;
                s_armed = 1U;
                dbg_ctrl_stage = 3U;
            }
        }

        if (s_armed && !both_online)
        {
            s_fault = CTRL_STATUS_FEEDBACK_LOST;
        }
        else if (s_armed)
        {
            const uint32_t elapsed = now - s_t0;
            const float angle = relative_angle(measured->angle_raw, s_zero);
            const float err = bench_target(elapsed) - angle;

            if (fabsf(angle) > CTRL_TRAVEL_TRIP || fabsf(err) > CTRL_ERR_TRIP)
            {
                s_fault = CTRL_STATUS_TRACKING_TRIP;
            }
            else if (elapsed < CTRL_ACTIVE_MS)
            {
                const float rate = (float)measured->speed_rpm * CTRL_RPM_TO_COUNTS_S;
                cmd[CTRL_MOTOR] = (int16_t)PID_Update(&s_pid, position_error(err), rate, dt);
            }
            else
            {
                const float step = CTRL_SLEW_PER_SECOND * dt;
                s_pid.output -= clamp(s_pid.output, -step, step);
                cmd[CTRL_MOTOR] = (int16_t)s_pid.output;

                if (s_pid.output == 0.0f)
                {
                    s_armed = 0U;
                    s_finished = 1U;
                    dbg_ctrl_stage = 5U;
                    PID_Reset(&s_pid);
                }
            }
        }

        /* Faults send the zero-initialized commands immediately. */
        if (s_fault && s_armed)
        {
            s_armed = 0U;
            dbg_ctrl_stage = 4U;
            PID_Reset(&s_pid);
        }

        s_status = status | s_fault;
        Motor_CommandAll(cmd);
        osDelayUntil(next);
    }
}
