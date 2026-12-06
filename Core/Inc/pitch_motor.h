#ifndef PITCH_MOTOR_H
#define PITCH_MOTOR_H

#include <stdint.h>

typedef struct
{
    uint16_t angle;       /* 0..8191 raw mechanical encoder */
    int16_t  speed_rpm;   /* signed rotor rpm               */
    int16_t  current;     /* signed torque current          */
    uint8_t  temp_c;      /* motor temperature (C)          */
    uint8_t  online;      /* 1 if fresh feedback received   */
    uint32_t frames;      /* total valid feedback frames    */
    uint32_t last_tick;   /* HAL_GetTick() of last frame    */
} PitchMotorFeedback_t;

void    PitchMotor_Init(void);
void    PitchMotor_Poll(void);
uint8_t PitchMotor_GetFeedback(PitchMotorFeedback_t *out, uint32_t now_ms);
uint8_t PitchMotor_SendCommand(int16_t voltage_cmd, uint8_t stop);
uint8_t PitchMotor_StopConfirmed(void);
uint8_t PitchMotor_TxFailed(uint32_t now);
uint8_t PitchMotor_IsReady(void);
uint8_t PitchMotor_CanBusOff(void);

#endif /* PITCH_MOTOR_H */
