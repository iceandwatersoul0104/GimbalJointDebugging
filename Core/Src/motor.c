/**
  ******************************************************************************
  * @file    motor.c
  * @brief   Mixed DJI motor driver on CAN2 (GM6020 + M3510/820R).
  *
  * Feedback frame layout, 8 data bytes, big endian, same for GM6020 and for
  * the C620 / C610 / 820R ESC family:
  *   [0:1] encoder angle 0..8191
  *   [2:3] rotor speed, rpm, signed
  *   [4:5] torque current (GM6020) or actual current (ESC), signed
  *   [6]   temperature, Celsius
  *   [7]   reserved
  *
  * Feedback identifier:
  *   GM6020          0x205 + (node - 1), nodes 1..7
  *   C620/C610/820R  0x201 + (node - 1), nodes 1..8
  *
  * Command identifier:
  *   0x1FF  GM6020 nodes 1..4  (voltage)  |  ESC nodes 5..8 (current)
  *   0x2FF  GM6020 nodes 5..7  (voltage)
  *   0x200  C620 / C610 / 820R nodes 1..4 (current)
  ******************************************************************************
  */

#include <string.h>
#include "motor.h"
#include "FreeRTOS.h"
#include "task.h"

typedef struct
{
    uint8_t type;      /* motor_type_t                */
    uint8_t can_id;    /* node id written into the ESC */
} motor_desc_t;

/* Node assignment established on the bench (_tools/read_slots.py).
   Command frames: friction wheels answer on 0x200 (ESC nodes 1..4), the two
   GM6020 joints answer on 0x1FF (voltage, nodes 1..4). The friction wheels sat
   silent until the 820R ESC was identified, because 0x1FF is not their frame. */
static const motor_desc_t s_desc[MOTOR_NUM] =
{
    { MOTOR_TYPE_820R,   1U },   /* MOTOR_FRIC_L : M3510 + 820R node 1, 0x201 */
    { MOTOR_TYPE_820R,   2U },   /* MOTOR_FRIC_R : M3510 + 820R node 2, 0x202 */
    { MOTOR_TYPE_GM6020, 2U },   /* MOTOR_PITCH  : 0x206, verified on bench  */
    { MOTOR_TYPE_GM6020, 1U }    /* MOTOR_YAW    : 0x205, verified on bench  */
};

static motor_feedback_t s_fb[MOTOR_NUM];

static int16_t get_i16_be(const uint8_t *src)
{
    return (int16_t)(((uint16_t)src[0] << 8) | (uint16_t)src[1]);
}

/* Clamp to +-limit and store as big endian. Shifting the signed value after a
   cast to uint32_t keeps two's complement intact for negative commands. */
static void put_i16_be(uint8_t *dst, int32_t v, int32_t limit)
{
    if (v > limit)
    {
        v = limit;
    }
    else if (v < -limit)
    {
        v = -limit;
    }

    dst[0] = (uint8_t)(((uint32_t)v >> 8) & 0xFFU);
    dst[1] = (uint8_t)((uint32_t)v & 0xFFU);
}

static uint32_t feedback_id(const motor_desc_t *d)
{
    if (d->type == (uint8_t)MOTOR_TYPE_GM6020)
    {
        return 0x205U + (uint32_t)d->can_id - 1U;
    }

    return 0x201U + (uint32_t)d->can_id - 1U;
}

static int32_t command_limit(const motor_desc_t *d)
{
    switch (d->type)
    {
        case (uint8_t)MOTOR_TYPE_GM6020: return (int32_t)GM6020_CMD_MAX;
        case (uint8_t)MOTOR_TYPE_C620:   return (int32_t)C620_CMD_MAX;
        case (uint8_t)MOTOR_TYPE_C610:   return (int32_t)C610_CMD_MAX;
        case (uint8_t)MOTOR_TYPE_820R:   return (int32_t)C820R_CMD_MAX;
        default:                         return 0;
    }
}

void Motor_Init(void)
{
    (void)memset(s_fb, 0, sizeof(s_fb));
}

void Motor_OnFrame(const BSP_CAN_Frame_t *frame)
{
    uint8_t i;

    if (frame == NULL)
    {
        return;
    }
    /* Standard 11-bit identifiers only, and at least the seven used bytes. */
    if ((frame->is_ext != 0U) || (frame->len < 7U))
    {
        return;
    }

    for (i = 0U; i < (uint8_t)MOTOR_NUM; i++)
    {
        motor_feedback_t *fb;

        if (frame->id != feedback_id(&s_desc[i]))
        {
            continue;
        }

        fb = &s_fb[i];

        /* Keep the higher-priority control task from reading a partial update. */
        taskENTER_CRITICAL();
        fb->angle_raw    = (uint16_t)get_i16_be(&frame->data[0]);
        fb->speed_rpm    = get_i16_be(&frame->data[2]);
        fb->current_raw  = get_i16_be(&frame->data[4]);
        fb->temp_c       = frame->data[6];
        fb->rx_count++;
        fb->last_rx_tick = frame->rx_tick;
        fb->online       = 1U;
        taskEXIT_CRITICAL();
        return;
    }
    /* Frames from nodes that are not in the table are silently dropped. */
}

void Motor_CommandAll(const int16_t cmd[MOTOR_NUM])
{
    /* Zeroed on purpose: every one of the eight bytes is a command for some
       node, so an uninitialised byte would drive a motor we did not mean to
       touch. Nodes absent from s_desc therefore receive 0, not garbage. */
    uint8_t p1ff[8] = { 0U };   /* GM6020 nodes 1..4, C620 nodes 5..8 */
    uint8_t p2ff[8] = { 0U };   /* GM6020 nodes 5..7                  */
    uint8_t p200[8] = { 0U };   /* C620 / C610 nodes 1..4             */
    uint8_t use1ff = 0U;
    uint8_t use2ff = 0U;
    uint8_t use200 = 0U;
    uint8_t i;

    for (i = 0U; i < (uint8_t)MOTOR_NUM; i++)
    {
        const motor_desc_t *d = &s_desc[i];
        uint8_t *payload;
        uint8_t  offset;

        if (d->type == (uint8_t)MOTOR_TYPE_GM6020)
        {
            if (d->can_id <= 4U)
            {
                payload  = p1ff;
                offset   = (uint8_t)((d->can_id - 1U) * 2U);
                use1ff   = 1U;
            }
            else
            {
                payload  = p2ff;
                offset   = (uint8_t)((d->can_id - 5U) * 2U);
                use2ff   = 1U;
            }
        }
        else
        {
            /* C620 / C610: nodes 1..4 on 0x200, nodes 5..8 share 0x1FF. */
            if (d->can_id <= 4U)
            {
                payload  = p200;
                offset   = (uint8_t)((d->can_id - 1U) * 2U);
                use200   = 1U;
            }
            else
            {
                payload  = p1ff;
                offset   = (uint8_t)((d->can_id - 5U) * 2U);
                use1ff   = 1U;
            }
        }

        put_i16_be(&payload[offset], (int32_t)cmd[i], command_limit(d));
    }

    if (use1ff != 0U)
    {
        (void)BSP_CAN2_Send(0x1FFU, p1ff, 8U, 0U);
    }
    if (use2ff != 0U)
    {
        (void)BSP_CAN2_Send(0x2FFU, p2ff, 8U, 0U);
    }
    if (use200 != 0U)
    {
        (void)BSP_CAN2_Send(0x200U, p200, 8U, 0U);
    }
}

void Motor_RefreshOnline(uint32_t timeout_ms)
{
    uint32_t now = osKernelGetTickCount();
    uint8_t  i;

    for (i = 0U; i < (uint8_t)MOTOR_NUM; i++)
    {
        s_fb[i].online = ((s_fb[i].rx_count != 0U) &&
                          ((now - s_fb[i].last_rx_tick) < timeout_ms)) ? 1U : 0U;
    }
}

const motor_feedback_t *Motor_Get(motor_index_t idx)
{
    if ((uint32_t)idx >= (uint32_t)MOTOR_NUM)
    {
        return NULL;
    }

    return &s_fb[idx];
}

float Motor_AngleDeg(motor_index_t idx)
{
    if ((uint32_t)idx >= (uint32_t)MOTOR_NUM)
    {
        return 0.0f;
    }

    return (float)s_fb[idx].angle_raw * MOTOR_DEG_PER_COUNT;
}
