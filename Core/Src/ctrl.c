/**
  ******************************************************************************
  * @file    ctrl.c
  * @brief   Position loop for the pitch and yaw GM6020 joints.
  *
  * WHY THIS SHAPE
  *   A GM6020 in voltage mode already closes a speed loop internally, so an
  *   outer position loop only has to produce a voltage that is proportional to
  *   the angle error. That is why the first tuning set is mostly kp: adding a
  *   large ki on top of an unknown inner speed loop is how gimbals start to
  *   oscillate.
  *
  * WHY A SINE SWEEP
  *   A fixed step would slam the joint against its mechanical stop and leave no
  *   way to judge damping. A slow sine keeps the motion bounded, makes overshoot
  *   obvious, and needs no external command source to prove the loop is wired
  *   correctly.
  *
  * SAFETY
  *   - The command is clamped well below the +-30000 full scale.
  *   - Both joints must report a feedback frame before the zero point is
  *     latched, otherwise the setpoint would orbit a garbage origin.
  *   - If feedback times out, both axes are commanded to zero.
  ******************************************************************************
  */

#include <math.h>
#include "ctrl.h"
#include "motor.h"
#include "cmsis_os.h"

/* Keep the autonomous bench sweep disabled in the USB diagnostic build. */
#ifndef CTRL_ENABLE
#define CTRL_ENABLE           0
#endif

/* Loop rate. 1 kHz matches the GM6020 feedback rate, so there is exactly one
   fresh sample per iteration. */
#define CTRL_PERIOD_TICKS     1U

/* Original bench amplitude per CAN node, now named by the physical axis. */
#define CTRL_PITCH_AMP        400.0f
#define CTRL_YAW_AMP          300.0f
/* One full sine cycle. Shortened from 6 s until the motion stops looking slow;
   1 s is still well inside what the loop can follow at this amplitude. */
#define CTRL_SWEEP_MS         1000U
/* Amplitude ramps from zero over this interval after arming, so the joint never
   sees a step. A step is what makes a gimbal snap and then ring. */
#define CTRL_RAMP_MS          2000U

/* Command clamp. 8000/30000 of 24 V is 6.4 V, enough to break the yaw axis
   free without letting a runaway command reach the motor's full 24 V. */
#define CTRL_OUT_LIMIT        8000.0f
/* Errors below this are treated as settled, which stops the loop from chasing
   encoder noise. 25 counts = 1.1 deg. */
#define CTRL_DEADBAND         25.0f
/* Trip level. If the setpoint and the measurement ever disagree by more than
   this, something is wrong (mechanical stop, lost feedback, wrong zero) and the
   safe answer is zero volts. 1200 counts = 52.7 deg. */
#define CTRL_ERR_TRIP         1200.0f

/* Derivative low-pass coefficient. Differentiating a 13-bit encoder at 1 kHz
   turns one count of quantisation noise into 1000 counts/s, which is why an
   unfiltered kd made both joints buzz without visibly moving. At 1 kHz an alpha
   of 0.1 puts the corner near 16 Hz: slow enough to ignore encoder noise, fast
   enough to still damp the loop. */
#define CTRL_D_ALPHA          0.1f

#define CTRL_COUNTS           8192.0f
#define CTRL_HALF             4096.0f

/* Feedback older than this marks the axis offline. GM6020 reports at 1 kHz, so
   five missed frames already means something is wrong. */
#define CTRL_ONLINE_TIMEOUT   50U

static pid_t    s_pid_pitch;
static pid_t    s_pid_yaw;
static uint16_t s_zero_pitch;
static uint16_t s_zero_yaw;
static uint32_t s_t0;
static uint8_t  s_armed;
static uint8_t  s_fault;
static volatile uint8_t s_status;

/* Read over SWD by _tools/diag_ctrl.py. Nothing in the firmware consumes them,
   so volatile is what keeps the optimiser from deleting the stores. */
volatile uint32_t dbg_ctrl_loops;
volatile uint32_t dbg_ctrl_rx_pitch;
volatile uint32_t dbg_ctrl_rx_yaw;
volatile uint8_t  dbg_ctrl_stage;

void PID_Init(pid_t *p, float kp, float ki, float kd,
              float out_limit, float integ_limit)
{
    p->kp          = kp;
    p->ki          = ki;
    p->kd          = kd;
    p->out_limit   = out_limit;
    p->integ_limit = integ_limit;
    p->integ       = 0.0f;
    p->prev_err    = 0.0f;
    p->d_state     = 0.0f;
    p->seeded      = 0U;
}

void PID_Reset(pid_t *p)
{
    p->integ    = 0.0f;
    p->prev_err = 0.0f;
    p->d_state  = 0.0f;
    p->seeded   = 0U;
}

float PID_Update(pid_t *p, float err, float dt)
{
    float deriv;
    float out;

    if (dt < 1.0e-6f)
    {
        dt = 1.0e-6f;
    }

    if (fabsf(err) < CTRL_DEADBAND)
    {
        err = 0.0f;
    }

    if (p->seeded == 0U)
    {
        p->prev_err = err;
        p->seeded   = 1U;
    }

    /* Integrate only while the output is not saturated; a simple clamp keeps
       the term bounded without a full anti-windup state machine. */
    if (p->ki != 0.0f)
    {
        p->integ += p->ki * err * dt;

        if (p->integ > p->integ_limit)
        {
            p->integ = p->integ_limit;
        }
        else if (p->integ < -p->integ_limit)
        {
            p->integ = -p->integ_limit;
        }
    }

    deriv = (err - p->prev_err) / dt;
    p->prev_err = err;

    /* One-pole low pass on the derivative. Without it the term is pure encoder
       quantisation amplified by 1/dt, which is audible as a buzz. */
    p->d_state += CTRL_D_ALPHA * (deriv - p->d_state);

    out = (p->kp * err) + p->integ + (p->kd * p->d_state);

    if (out > p->out_limit)
    {
        out = p->out_limit;
    }
    else if (out < -p->out_limit)
    {
        out = -p->out_limit;
    }

    return out;
}

/* Folds an angle difference into +-4096 counts so that a setpoint just across
   the 0/8191 seam produces a small error instead of a full-turn one. */
static float wrap_err(float e)
{
    while (e > CTRL_HALF)
    {
        e -= CTRL_COUNTS;
    }
    while (e < -CTRL_HALF)
    {
        e += CTRL_COUNTS;
    }
    return e;
}

void Ctrl_Init(void)
{
    /* First tuning pass: kp only. A GM6020 already closes its own speed loop,
       so the outer position error alone is usually enough to reach a setpoint;
       adding derivative or integral before the direction is proven is how a
       gimbal turns into an oscillator. kd returns once the direction is known
       and the filtered derivative can be sized against real data. */
    /* Integral was tried and removed: at a 6 s sweep the accumulated term kept
       pushing after the joint had arrived, and pitch overshot its target by
       nearly double. Pure proportional tracking is smoother here because the
       GM6020 already closes its own speed loop. */
    /* Tuned by hand on the bench and frozen: see CTRL_PARAMS.md. kp only, with
       the sweep at 1 s. Raising kp further was not needed once the operator
       confirmed the motion and the back-drive feel at these values. */
    PID_Init(&s_pid_pitch, 12.0f, 0.0f, 0.0f, CTRL_OUT_LIMIT, 0.0f);
    PID_Init(&s_pid_yaw,    6.0f, 0.0f, 0.0f, CTRL_OUT_LIMIT, 0.0f);

    s_zero_pitch = 0U;
    s_zero_yaw   = 0U;
    s_armed      = 0U;
    s_t0         = 0U;
    s_fault      = 0U;
    s_status     = 0U;

    dbg_ctrl_loops    = 0U;
    dbg_ctrl_rx_pitch = 0U;
    dbg_ctrl_rx_yaw   = 0U;
    dbg_ctrl_stage    = 0U;
}

uint8_t Ctrl_GetStatus(void)
{
    return s_status;
}

void Ctrl_Task(void *argument)
{
    uint32_t next;
    uint32_t prev;

    (void)argument;

    PID_Reset(&s_pid_pitch);
    PID_Reset(&s_pid_yaw);

    dbg_ctrl_stage = 2U;

    prev = osKernelGetTickCount();
    next = prev;

    for (;;)
    {
        const motor_feedback_t *pitch = Motor_Get(MOTOR_PITCH);
        const motor_feedback_t *yaw = Motor_Get(MOTOR_YAW);
        const uint32_t now = osKernelGetTickCount();
        const float dt = (float)(now - prev) * 0.001f;
        int16_t cmd[MOTOR_NUM] = {0};
        uint8_t status;
        uint8_t both_online;

        next += CTRL_PERIOD_TICKS;

        /* If a debugger halt or a long ISR pushed us past the deadline, resync
           instead of trying to catch up with a burst of iterations. */
        if ((int32_t)(now - next) > 0)
        {
            next = now + CTRL_PERIOD_TICKS;
        }

        prev = now;

        Motor_RefreshOnline(CTRL_ONLINE_TIMEOUT);
        status = (pitch->online ? CTRL_STATUS_PITCH_ONLINE : 0U) |
                 (yaw->online ? CTRL_STATUS_YAW_ONLINE : 0U);
        both_online = pitch->online && yaw->online;

        if ((s_armed == 0U) && (s_fault == 0U))
        {
            dbg_ctrl_loops++;
            dbg_ctrl_rx_pitch = pitch->rx_count;
            dbg_ctrl_rx_yaw   = yaw->rx_count;

            if ((CTRL_ENABLE != 0) && both_online)
            {
                s_zero_pitch   = pitch->angle_raw;
                s_zero_yaw     = yaw->angle_raw;
                s_t0           = now;
                s_armed        = 1U;
                dbg_ctrl_stage = 3U;
            }
        }

        if ((s_armed != 0U) && !both_online)
        {
            s_fault = CTRL_STATUS_FEEDBACK_LOST;
        }
        else if (s_armed != 0U)
        {
            float phase = (float)((now - s_t0) % CTRL_SWEEP_MS) / (float)CTRL_SWEEP_MS;
            float wave  = sinf(phase * 6.2831853f);
            float ramp  = (float)(now - s_t0) / (float)CTRL_RAMP_MS;
            float err_pitch;
            float err_yaw;

            /* Grows the amplitude from nothing instead of starting at full
               swing, so the joint never sees a step at arm time. */
            if (ramp > 1.0f)
            {
                ramp = 1.0f;
            }

            err_pitch = wrap_err((float)s_zero_pitch + (CTRL_PITCH_AMP * ramp * wave) - pitch->angle_raw);
            err_yaw   = wrap_err((float)s_zero_yaw   + (CTRL_YAW_AMP   * ramp * wave) - yaw->angle_raw);

            if ((fabsf(err_pitch) > CTRL_ERR_TRIP) || (fabsf(err_yaw) > CTRL_ERR_TRIP))
            {
                s_fault = CTRL_STATUS_TRACKING_TRIP;
            }
            else
            {
                cmd[MOTOR_PITCH] = (int16_t)PID_Update(&s_pid_pitch, err_pitch, dt);
                cmd[MOTOR_YAW]   = (int16_t)PID_Update(&s_pid_yaw,   err_yaw,   dt);
            }
        }
        if ((s_armed != 0U) && (s_fault != 0U))
        {
            s_armed = 0U;
            dbg_ctrl_stage = 4U;
            PID_Reset(&s_pid_pitch);
            PID_Reset(&s_pid_yaw);
        }

        s_status = status | s_fault;
        Motor_CommandAll(cmd);

        osDelayUntil(next);
    }
}
