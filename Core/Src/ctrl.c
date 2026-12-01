/**
 * @file ctrl.c
 * @brief PID loops with output limits, slew limiting and anti-windup.
 */

#include "ctrl.h"

#define CTRL_SLEW_PER_SECOND  2200.0f
#define CTRL_D_TAU_SECONDS    0.025f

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
