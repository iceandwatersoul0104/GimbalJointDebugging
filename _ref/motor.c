/**
  ******************************************************************************
  * @file    motor.c
  * @brief   DJI CAN motor abstraction implementation.
  *
  * Wire format reminder: multi-byte fields on a CAN frame are big-endian,
  * while Cortex-M is little-endian. Every 16-bit value below is therefore
  * assembled and split byte by byte -- never with a pointer cast.
  ******************************************************************************
  */

#include <string.h>
#include "motor.h"

Motor_t g_motor[MOTOR_NUM];

/* Configured wiring. Edit type / can_id here, nowhere else.
   If the friction wheels turn out to be M3508 + C620, swap their type to
   MOTOR_TYPE_M3508 and keep the ids below 5 so they stay on frame 0x200. */
static const struct
{
  MotorType_e type;
  MotorRole_e role;
  uint8_t     can_id;
} s_motor_cfg[MOTOR_NUM] =
{
  { MOTOR_TYPE_GM6020, MOTOR_ROLE_FRICTION_1, 1U },
  { MOTOR_TYPE_GM6020, MOTOR_ROLE_FRICTION_2, 2U },
  { MOTOR_TYPE_GM6020, MOTOR_ROLE_PITCH,      3U },
  { MOTOR_TYPE_GM6020, MOTOR_ROLE_YAW,        4U }
};

static int16_t get_i16_be(const uint8_t *src)
{
  return (int16_t)(((uint16_t)src[0] << 8) | (uint16_t)src[1]);
}

static void put_i16_be(uint8_t *dst, int16_t value)
{
  uint16_t raw = (uint16_t)value;

  dst[0] = (uint8_t)(raw >> 8);
  dst[1] = (uint8_t)(raw & 0xFFU);
}

void Motor_Init(void)
{
  uint8_t i;

  (void)memset(g_motor, 0, sizeof(g_motor));

  for (i = 0U; i < MOTOR_NUM; i++)
  {
    g_motor[i].type   = s_motor_cfg[i].type;
    g_motor[i].role   = s_motor_cfg[i].role;
    g_motor[i].can_id = s_motor_cfg[i].can_id;

    g_motor[i].fb_id = (s_motor_cfg[i].type == MOTOR_TYPE_GM6020)
                       ? (0x204U + s_motor_cfg[i].can_id)
                       : (0x200U + s_motor_cfg[i].can_id);
  }
}

void Motor_Parse(const BSP_CAN_Frame_t *frame)
{
  uint8_t i;

  if ((frame == NULL) || (frame->is_ext != 0U) || (frame->len < 6U))
  {
    return;
  }

  for (i = 0U; i < MOTOR_NUM; i++)
  {
    if (g_motor[i].fb_id != frame->id)
    {
      continue;
    }

    /* Both families share one layout: angle, speed, current, temperature. */
    g_motor[i].angle     = (uint16_t)get_i16_be(&frame->data[0]);
    g_motor[i].speed_rpm = get_i16_be(&frame->data[2]);
    g_motor[i].current   = get_i16_be(&frame->data[4]);
    g_motor[i].temp_c    = (frame->len >= 7U) ? frame->data[6] : 0U;

    g_motor[i].rx_count++;
    g_motor[i].last_rx_tick = HAL_GetTick();
    return;
  }
  /* Frames from motors that are not in the table are silently dropped. */
}

void Motor_SendAll(void)
{
  uint8_t buf_gm_1_4[8] = {0U};   /* GM6020 id 1..4 -> 0x1FF */
  uint8_t buf_gm_5_7[8] = {0U};   /* GM6020 id 5..7 -> 0x2FF */
  uint8_t buf_m_1_4[8]  = {0U};   /* M3508  id 1..4 -> 0x200 */
  uint8_t buf_m_5_8[8]  = {0U};   /* M3508  id 5..8 -> 0x1FF */
  uint8_t has_gm_1_4 = 0U;
  uint8_t has_gm_5_7 = 0U;
  uint8_t has_m_1_4  = 0U;
  uint8_t has_m_5_8  = 0U;
  uint8_t i;

  for (i = 0U; i < MOTOR_NUM; i++)
  {
    int16_t   cmd = g_motor[i].cmd;
    uint8_t   id  = g_motor[i].can_id;

    if (g_motor[i].type == MOTOR_TYPE_GM6020)
    {
      if (cmd > GM6020_CMD_MAX)  { cmd = GM6020_CMD_MAX; }
      if (cmd < -GM6020_CMD_MAX) { cmd = -GM6020_CMD_MAX; }

      if ((id >= 1U) && (id <= 4U))
      {
        put_i16_be(&buf_gm_1_4[(id - 1U) * 2U], cmd);
        has_gm_1_4 = 1U;
      }
      else if ((id >= 5U) && (id <= 7U))
      {
        put_i16_be(&buf_gm_5_7[(id - 5U) * 2U], cmd);
        has_gm_5_7 = 1U;
      }
    }
    else /* MOTOR_TYPE_M3508 */
    {
      if (cmd > M3508_CMD_MAX)  { cmd = M3508_CMD_MAX; }
      if (cmd < -M3508_CMD_MAX) { cmd = -M3508_CMD_MAX; }

      if ((id >= 1U) && (id <= 4U))
      {
        put_i16_be(&buf_m_1_4[(id - 1U) * 2U], cmd);
        has_m_1_4 = 1U;
      }
      else if ((id >= 5U) && (id <= 8U))
      {
        put_i16_be(&buf_m_5_8[(id - 5U) * 2U], cmd);
        has_m_5_8 = 1U;
      }
    }
  }

  /* One frame per group, not one frame per motor: this is what keeps a 4-motor
     control loop inside a single millisecond. */
  if (has_gm_1_4 != 0U)
  {
    (void)BSP_CAN2_Send(DJI_CMD_ID_1FF, buf_gm_1_4, 8U, 0U);
  }
  if (has_gm_5_7 != 0U)
  {
    (void)BSP_CAN2_Send(DJI_CMD_ID_2FF, buf_gm_5_7, 6U, 0U);
  }
  if (has_m_1_4 != 0U)
  {
    (void)BSP_CAN2_Send(DJI_CMD_ID_200, buf_m_1_4, 8U, 0U);
  }
  if (has_m_5_8 != 0U)
  {
    (void)BSP_CAN2_Send(DJI_CMD_ID_1FF, buf_m_5_8, 8U, 0U);
  }
}

float Motor_AngleDeg(const Motor_t *motor)
{
  if (motor == NULL)
  {
    return 0.0f;
  }

  /* DJI encoders report 0..8191 per mechanical revolution. */
  return ((float)motor->angle * 360.0f) / 8192.0f;
}

uint8_t Motor_IsOnline(const Motor_t *motor)
{
  if ((motor == NULL) || (motor->rx_count == 0U))
  {
    return 0U;
  }

  return ((HAL_GetTick() - motor->last_rx_tick) < MOTOR_RX_TIMEOUT_MS) ? 1U : 0U;
}
