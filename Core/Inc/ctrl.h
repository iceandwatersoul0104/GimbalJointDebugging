/**
  ******************************************************************************
  * @file    ctrl.h
  * @brief   Position loop for the pitch and yaw GM6020 joints.
  *
  * The 1 kHz task reports diagnostic status and can test one standalone
  * gimbal axis at a time with a bounded trajectory.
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

/* One PID loop. Use consistent units for each controller's error and feedback. */
typedef struct
{
    float   kp;
    float   ki;
    float   kd;
    float   out_limit;    /* symmetric clamp on the command              */
    float   integ_limit;  /* symmetric clamp on the integrator           */
    float   integ;        /* integrator state                            */
    float   d_state;      /* filtered measured rate                      */
    float   output;       /* previous rate-limited command               */
} pid_t;

void  PID_Init(pid_t *p, float kp, float ki, float kd,
               float out_limit, float integ_limit);
void  PID_Reset(pid_t *p);
float PID_Update(pid_t *p, float err, float measured_rate, float dt);
float PID_UpdateWithFeedforward(pid_t *p, float err, float measured_rate, float dt,
                                float feedforward, float rise_per_second,
                                float release_per_second);

/* Read-only status snapshot, published by the control task. */
#define CTRL_STATUS_PITCH_ONLINE  0x01U
#define CTRL_STATUS_YAW_ONLINE    0x02U
#define CTRL_STATUS_FEEDBACK_LOST 0x04U
#define CTRL_STATUS_TRACKING_TRIP 0x08U

uint8_t Ctrl_GetStatus(void);

/* Initializes the controller. The bench test captures its origin later. */
void  Ctrl_Init(void);
void  Ctrl_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* CTRL_H */
