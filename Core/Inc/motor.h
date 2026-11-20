/**
  ******************************************************************************
  * @file    motor.h
  * @brief   Mixed DJI motor driver on CAN2.
  *
  * Bus layout established on the real hardware (2026-11-19):
  *   0x201 / 0x202  M3510 through an 820R ESC, nodes 1 and 2  -> friction wheels
  *   0x205 / 0x206  GM6020, nodes 1 and 2                     -> yaw and pitch
  *
  * Two different command frames are in use, which is why the friction wheels had
  * never moved before the ESC type was known:
  *   0x1FF  GM6020 nodes 1..4 (voltage, +-30000)
  *   0x200  C620 / C610 / 820R nodes 1..4 (current)
  *
  * 0x1FF is shared by GM6020 nodes 1..4 and C620-family nodes 5..8. Our ESC
  * nodes are 1 and 2, so they live on 0x200 and the two groups never collide.
  ******************************************************************************
  */

#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "bsp_can.h"

/* GM6020 voltage command: -30000..+30000 maps to roughly -24V..+24V. */
#define GM6020_CMD_MAX        30000
/* M3508 through a C620 ESC: -16384..+16384 maps to -20A..+20A. */
#define C620_CMD_MAX          16384
/* M2006 through a C610 ESC: -10000..+10000 maps to -10A..+10A. */
#define C610_CMD_MAX          10000
/* M3510 through an 820R ESC: -10000..+10000. Same numeric range as the C610
   but a different motor, so it keeps its own name to avoid a silent mix-up. */
#define C820R_CMD_MAX         10000

/* Encoder is 13 bit: 0..8191 over one mechanical revolution (8192 counts).
   Valid for GM6020 directly; the C620 value is the ROTOR angle, which wraps
   3591/187 = 19.2 times per output-shaft turn. */
#define MOTOR_DEG_PER_COUNT   (360.0f / 8192.0f)

typedef enum
{
    MOTOR_TYPE_GM6020 = 0,   /* voltage mode,  0x1FF / 0x2FF          */
    MOTOR_TYPE_C620   = 1,   /* current mode,  0x200 for nodes 1..4   */
    MOTOR_TYPE_C610   = 2,   /* same frames as C620, smaller range    */
    MOTOR_TYPE_820R   = 3    /* M3510 ESC, same frames as C620        */
} motor_type_t;

typedef enum
{
    MOTOR_FRIC_L = 0,   /* M3510 + 820R node 1, 0x201 */
    MOTOR_FRIC_R,       /* M3510 + 820R node 2, 0x202 */
    MOTOR_PITCH,        /* GM6020 node 2, 0x206       */
    MOTOR_YAW,          /* GM6020 node 1, 0x205       */
    MOTOR_NUM
} motor_index_t;

typedef struct
{
    uint16_t angle_raw;      /* 0..8191, one turn of the encoder         */
    int16_t  speed_rpm;      /* rotor rpm; for C620 divide by 19.2032 for
                                the output shaft, GM6020 is direct       */
    int16_t  current_raw;    /* torque current (GM6020) / current (C620) */
    uint8_t  temp_c;         /* degrees Celsius                          */
    uint8_t  online;         /* 1 while feedback arrives inside timeout  */
    uint32_t rx_count;       /* frames seen since boot                   */
    uint32_t last_rx_tick;   /* osKernelGetTickCount() at last frame     */
} motor_feedback_t;

void  Motor_Init(void);
void  Motor_OnFrame(const BSP_CAN_Frame_t *frame);
void  Motor_CommandAll(const int16_t cmd[MOTOR_NUM]);
void  Motor_RefreshOnline(uint32_t timeout_ms);
const motor_feedback_t *Motor_Get(motor_index_t idx);
float Motor_AngleDeg(motor_index_t idx);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
