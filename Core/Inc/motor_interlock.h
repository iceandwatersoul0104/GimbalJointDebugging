#ifndef MOTOR_INTERLOCK_H
#define MOTOR_INTERLOCK_H

#include <stdbool.h>
#include <stdint.h>

#define MOTOR_HL_DWELL_MS 150U
#define MOTOR_POWER_SETTLE_MS 150U
#define MOTOR_START_TIMEOUT_MS 1200U

typedef enum
{
    MOTOR_REQUEST_INVALID,
    MOTOR_REQUEST_HL,
    MOTOR_REQUEST_CL,
    MOTOR_REQUEST_OFF
} MotorRequest_t;

typedef enum
{
    MOTOR_LOCKED,
    MOTOR_WAIT_HL,
    MOTOR_HL_ACKNOWLEDGED,
    MOTOR_WAIT_FEEDBACK,
    MOTOR_RUNNING
} MotorInterlockPhase_t;

typedef struct
{
    MotorInterlockPhase_t phase;
    MotorRequest_t armed_mode;
    uint32_t since;
} MotorInterlock_t;

static inline void MotorInterlock_Lock(MotorInterlock_t *state)
{
    state->phase = MOTOR_LOCKED;
    state->armed_mode = MOTOR_REQUEST_INVALID;
}

static inline MotorInterlockPhase_t MotorInterlock_Step(
    MotorInterlock_t *state, uint32_t now, MotorRequest_t request, bool neutral,
    bool inputs_ok, bool feedback_ok)
{
    if (request == MOTOR_REQUEST_HL)
    {
        if (!neutral)
        {
            MotorInterlock_Lock(state);
        }
        else if (state->phase != MOTOR_WAIT_HL && state->phase != MOTOR_HL_ACKNOWLEDGED)
        {
            state->phase = MOTOR_WAIT_HL;
            state->armed_mode = MOTOR_REQUEST_INVALID;
            state->since = now;
        }
        else if (now - state->since >= MOTOR_HL_DWELL_MS)
        {
            state->phase = MOTOR_HL_ACKNOWLEDGED;
        }
        return state->phase;
    }

    if ((request != MOTOR_REQUEST_CL && request != MOTOR_REQUEST_OFF) || !inputs_ok)
    {
        MotorInterlock_Lock(state);
    }
    else if (state->phase == MOTOR_HL_ACKNOWLEDGED && neutral)
    {
        state->phase = MOTOR_WAIT_FEEDBACK;
        state->armed_mode = request;
        state->since = now;
    }
    else if (state->armed_mode != request)
    {
        MotorInterlock_Lock(state);
    }
    else if (state->phase == MOTOR_WAIT_FEEDBACK)
    {
        if (!neutral || now - state->since >= MOTOR_START_TIMEOUT_MS)
        {
            MotorInterlock_Lock(state);
        }
        else if (now - state->since >= MOTOR_POWER_SETTLE_MS && feedback_ok)
        {
            state->phase = MOTOR_RUNNING;
        }
    }
    else if (state->phase != MOTOR_RUNNING || !feedback_ok)
    {
        MotorInterlock_Lock(state);
    }

    return state->phase;
}

#endif
