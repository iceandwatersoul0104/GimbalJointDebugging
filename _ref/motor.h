/**
  ******************************************************************************
  * @file    motor.h
  * @brief   DJI CAN motor abstraction (GM6020 / M3508) for CtrBoard-H7.
  *
  * Four motors on FDCAN2:
  *   index 0  friction wheel 1
  *   index 1  friction wheel 2
  *   index 2  pitch
  *   index 3  yaw
  *
  * Change MOTOR_TYPE_* in the table inside motor.c when a friction wheel turns
  * out to be an M3508 + C620 instead of a GM6020. Nothing else needs editing.
  ******************************************************************************
  */

#ifndef __MOTOR_H__
#define __MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "bsp_can.h"

#define MOTOR_NUM              4U

/* A motor that has not answered for this long is considered offline. */
#define MOTOR_RX_TIMEOUT_MS    100U

/* GM6020 voltage command range, millivolt-equivalent as used by DJI. */
#define GM6020_CMD_MAX         30000
/* M3508 current command range as used by C620. */
#define M3508_CMD_MAX          16384

/* Command frame identifiers. Note the deliberate trap: 0x1FF carries GM6020
   ID 1-4 but M3508 ID 5-8, so mixing the two families on one bus forces you to
   put them in different ID ranges. */
#define DJI_CMD_ID_1FF         0x1FFU
#define DJI_CMD_ID_2FF         0x2FFU
#define DJI_CMD_ID_200         0x200U

typedef enum
{
  MOTOR_TYPE_GM6020 = 0,   /* feedback 0x205+id, command 0x1FF / 0x2FF */
  MOTOR_TYPE_M3508  = 1    /* feedback 0x200+id, command 0x200 / 0x1FF */
} MotorType_e;

typedef enum
{
  MOTOR_ROLE_FRICTION_1 = 0,
  MOTOR_ROLE_FRICTION_2 = 1,
  MOTOR_ROLE_PITCH      = 2,
  MOTOR_ROLE_YAW        = 3
} MotorRole_e;

typedef struct
{
  MotorType_e type;
  MotorRole_e role;

  uint8_t  can_id;          /* 1..8, set by the motor's own ID switch/tool  */
  uint32_t fb_id;           /* derived from type + can_id                  */

  /* --- feedback, written by Motor_Parse() in CanRxTask ------------------- */
  volatile uint16_t angle;        /* 0..8191 = one mechanical revolution    */
  volatile int16_t  speed_rpm;    /* signed, rpm                            */
  volatile int16_t  current;      /* signed, torque current (0.01 A-ish)    */
  volatile uint8_t  temp_c;
  volatile uint32_t rx_count;     /* frames received since boot             */
  volatile uint32_t last_rx_tick; /* HAL tick of the last valid frame       */

  /* --- command, consumed by motor.c when the frame is assembled ---------- */
  volatile int16_t  cmd;          /* GM6020: -30000..30000 / M3508: -16384..16384 */
} Motor_t;

extern Motor_t g_motor[MOTOR_NUM];

/* Fills the table constants. No RTOS objects involved, safe before the
   scheduler starts. */
void Motor_Init(void);

/* Dispatch one received frame to the matching motor. Ignored when the id does
   not belong to any configured motor, so foreign traffic is harmless. */
void Motor_Parse(const BSP_CAN_Frame_t *frame);

/* Build and transmit the control frames for every motor. Called from the 1 kHz
   task; groups ids so that one frame serves up to four motors. */
void Motor_SendAll(void);

/* Convenience: mechanical angle as 0.0..360.0 degrees. */
float Motor_AngleDeg(const Motor_t *motor);

/* Non-zero while the motor has answered within MOTOR_RX_TIMEOUT_MS. */
uint8_t Motor_IsOnline(const Motor_t *motor);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H__ */
