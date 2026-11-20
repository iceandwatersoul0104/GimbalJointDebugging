/**
  ******************************************************************************
  * @file    ctrl.h
  * @brief   Position loop for the pitch and yaw GM6020 joints.
  *
  * The loop runs from a 1 kHz task and produces GM6020 voltage commands. The
  * friction wheels are deliberately held at zero here: this file exists to get
  * the two gimbal joints moving under feedback, nothing else.
  *
  * Angle errors are handled in raw encoder counts (8192 per revolution), which
  * keeps the wrap-around arithmetic exact. Convert with MOTOR_DEG_PER_COUNT when
  * reporting to a human.
  ******************************************************************************
  */

#ifndef CTRL_H
#define CTRL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* One axis of a position loop. The derivative term is computed from the error
   rather than from the measurement, which is adequate here because the setpoint
   moves slowly compared with the 1 kHz sample rate. */
typedef struct
{
    float   kp;
    float   ki;
    float   kd;
    float   out_limit;    /* symmetric clamp on the command              */
    float   integ_limit;  /* symmetric clamp on the integrator           */
    float   integ;        /* integrator state                            */
    float   prev_err;     /* previous error, for the derivative term     */
    float   d_state;      /* low-pass filtered derivative                */
    uint8_t seeded;       /* 0 until prev_err holds a real sample        */
} pid_t;

void  PID_Init(pid_t *p, float kp, float ki, float kd,
               float out_limit, float integ_limit);
void  PID_Reset(pid_t *p);
float PID_Update(pid_t *p, float err, float dt);

/* Read-only status snapshot, published by the control task. */
#define CTRL_STATUS_PITCH_ONLINE  0x01U
#define CTRL_STATUS_YAW_ONLINE    0x02U
#define CTRL_STATUS_FEEDBACK_LOST 0x04U
#define CTRL_STATUS_TRACKING_TRIP 0x08U

uint8_t Ctrl_GetStatus(void);

/* Initializes the loops. The control task captures encoder centers later. */
void  Ctrl_Init(void);
void  Ctrl_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* CTRL_H */
