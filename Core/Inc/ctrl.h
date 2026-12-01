/**
  ******************************************************************************
  * @file    ctrl.h
  * @brief   Reusable PID loop for motor-speed control.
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

#ifdef __cplusplus
}
#endif

#endif /* CTRL_H */
