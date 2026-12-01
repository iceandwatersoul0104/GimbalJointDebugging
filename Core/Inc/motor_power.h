#ifndef MOTOR_POWER_H
#define MOTOR_POWER_H

#include "main.h"

/* CtrBoard-H7 V1.0, schematic page 3. Both XT30 power switches are active high. */
#define MOTOR_POWER_PINS (Power_OUT1_EN_Pin | Power_OUT2_EN_Pin)

static inline void MotorPower_Cut(void)
{
    if (__HAL_RCC_GPIOC_IS_CLK_ENABLED())
    {
        GPIOC->BSRR = (uint32_t)MOTOR_POWER_PINS << 16U;
        __DSB();
    }
}

static inline void MotorPower_Enable(void)
{
    GPIOC->BSRR = MOTOR_POWER_PINS;
    __DSB();
}

#endif
