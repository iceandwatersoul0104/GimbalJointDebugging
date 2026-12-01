#include <assert.h>
#include <stdio.h>
#include "motor_interlock.h"

static void acknowledge_hl(MotorInterlock_t *state, uint32_t now)
{
    assert(MotorInterlock_Step(state, now, MOTOR_REQUEST_HL, true, false, false) ==
           MOTOR_WAIT_HL);
    assert(MotorInterlock_Step(state, now + MOTOR_HL_DWELL_MS - 1U,
                              MOTOR_REQUEST_HL, true, false, false) == MOTOR_WAIT_HL);
    assert(MotorInterlock_Step(state, now + MOTOR_HL_DWELL_MS,
                              MOTOR_REQUEST_HL, true, false, false) == MOTOR_HL_ACKNOWLEDGED);
}

static void enter_run(MotorInterlock_t *state, uint32_t now, MotorRequest_t mode)
{
    assert(MotorInterlock_Step(state, now, mode, true, true, true) == MOTOR_WAIT_FEEDBACK);
    assert(MotorInterlock_Step(state, now + MOTOR_POWER_SETTLE_MS - 1U,
                              mode, true, true, true) == MOTOR_WAIT_FEEDBACK);
    assert(MotorInterlock_Step(state, now + MOTOR_POWER_SETTLE_MS,
                              mode, true, true, false) == MOTOR_WAIT_FEEDBACK);
    assert(MotorInterlock_Step(state, now + MOTOR_POWER_SETTLE_MS + 1U,
                              mode, true, true, true) == MOTOR_RUNNING);
}

int main(void)
{
    MotorInterlock_t state = {0};
    assert(MotorInterlock_Step(&state, 0U, MOTOR_REQUEST_OFF, true, true, true) ==
           MOTOR_LOCKED);
    assert(MotorInterlock_Step(&state, 1U, MOTOR_REQUEST_CL, true, true, true) ==
           MOTOR_LOCKED);
    assert(MotorInterlock_Step(&state, 2U, MOTOR_REQUEST_HL, true, false, false) ==
           MOTOR_WAIT_HL);
    assert(MotorInterlock_Step(&state, 20U, MOTOR_REQUEST_HL, false, false, false) ==
           MOTOR_LOCKED);
    assert(MotorInterlock_Step(&state, 30U, MOTOR_REQUEST_CL, true, true, true) ==
           MOTOR_LOCKED);
    acknowledge_hl(&state, 40U);
    assert(MotorInterlock_Step(&state, 200U, MOTOR_REQUEST_CL, false, true, true) ==
           MOTOR_LOCKED);
    acknowledge_hl(&state, 300U);
    enter_run(&state, 500U, MOTOR_REQUEST_CL);
    assert(MotorInterlock_Step(&state, 700U, MOTOR_REQUEST_CL, false, true, true) ==
           MOTOR_RUNNING);
    assert(MotorInterlock_Step(&state, 701U, MOTOR_REQUEST_OFF, true, true, true) ==
           MOTOR_LOCKED);
    acknowledge_hl(&state, 800U);
    enter_run(&state, 1000U, MOTOR_REQUEST_OFF);
    assert(MotorInterlock_Step(&state, 1200U, MOTOR_REQUEST_OFF, true, false, true) ==
           MOTOR_LOCKED);
    assert(MotorInterlock_Step(&state, 1201U, MOTOR_REQUEST_OFF, true, true, true) ==
           MOTOR_LOCKED);
    acknowledge_hl(&state, 1300U);
    enter_run(&state, 1500U, MOTOR_REQUEST_OFF);
    assert(MotorInterlock_Step(&state, 1700U, MOTOR_REQUEST_OFF, true, true, false) ==
           MOTOR_LOCKED);
    assert(MotorInterlock_Step(&state, 1701U, MOTOR_REQUEST_OFF, true, true, true) ==
           MOTOR_LOCKED);
    acknowledge_hl(&state, 1800U);
    assert(MotorInterlock_Step(&state, 2000U, MOTOR_REQUEST_OFF, true, true, false) ==
           MOTOR_WAIT_FEEDBACK);
    assert(MotorInterlock_Step(&state, 2000U + MOTOR_START_TIMEOUT_MS,
                              MOTOR_REQUEST_OFF, true, true, true) == MOTOR_LOCKED);
    acknowledge_hl(&state, 3300U);
    assert(MotorInterlock_Step(&state, 3500U, MOTOR_REQUEST_CL, true, true, false) ==
           MOTOR_WAIT_FEEDBACK);
    assert(MotorInterlock_Step(&state, 3501U, MOTOR_REQUEST_CL, false, true, false) ==
           MOTOR_LOCKED);
    acknowledge_hl(&state, UINT32_MAX - 100U);
    enter_run(&state, 60U, MOTOR_REQUEST_OFF);
    MotorInterlock_Lock(&state); /* Explicit fault or control-loop overrun. */
    assert(MotorInterlock_Step(&state, 400U, MOTOR_REQUEST_OFF, true, true, true) ==
           MOTOR_LOCKED);
    puts("motor interlock state transitions: PASS");
    return 0;
}
