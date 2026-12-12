#ifndef STM32_PROTOCOL_H
#define STM32_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RM_PROTO_SOF                    0xA5U
#define RM_PROTO_HEADER_SIZE            4U
#define RM_PROTO_CRC_SIZE               2U
#define RM_PROTO_MAX_PAYLOAD            64U

#define RM_PROTO_CMD_GIMBAL_COMMAND     0x01U
#define RM_PROTO_CMD_CHASSIS_NAV        0x02U
#define RM_PROTO_CMD_GIMBAL_STATE_EULER 0x81U
#define RM_PROTO_CMD_GIMBAL_STATE_QUAT  0x82U
#define RM_PROTO_CMD_CHASSIS_STATE      0x83U

#define RM_COLOR_BLUE                   0U
#define RM_COLOR_RED                    1U
#define RM_COLOR_UNKNOWN                255U

/* Bitmask flags for rm_chassis_nav_command_payload_t.flags (cmd_id = 0x02) */
#define RM_NAV_FLAG_ENABLE              (1U << 0) /* 1 = allow motion, 0 = active brake/stop        */
#define RM_NAV_FLAG_SPINTOP             (1U << 1) /* 1 = full-speed spintop while translating       */
#define RM_NAV_FLAG_FRAME_CHASSIS       (1U << 2) /* 0 = gimbal heading frame, 1 = chassis base_link*/

/* Bitmask flags for rm_chassis_state_payload_t.status_flags (cmd_id = 0x83) */
#define RM_CHASSIS_STATUS_NAV_MODE      (1U << 0) /* 1 = RC in CL+DOWN(ATTI) radar control mode     */
#define RM_CHASSIS_STATUS_NAV_ACTIVE    (1U << 1) /* 1 = valid 0x02 nav cmd enabled and driving     */
#define RM_CHASSIS_STATUS_SPINTOP       (1U << 2) /* 1 = chassis currently in spintop mode          */
#define RM_CHASSIS_STATUS_IMU_ONLINE    (1U << 3) /* 1 = HI14R2 IMU online                          */
#define RM_CHASSIS_STATUS_CAN_OK        (1U << 4) /* 1 = 4 wheels + Big Yaw CAN1 online             */
#define RM_CHASSIS_STATUS_RC_ONLINE     (1U << 5) /* 1 = DBUS remote online                         */

#if defined(__CC_ARM) || defined(__ARMCC_VERSION) || defined(_MSC_VER)
#pragma pack(push, 1)
#define RM_PACKED
#else
#define RM_PACKED __attribute__((packed))
#endif

/* Host -> MCU: cmd_id = 0x01, len = 14, total frame = 20 bytes */
typedef struct RM_PACKED
{
    float    yaw;       /* target world yaw (rad, left/CCW positive)       */
    float    pitch;     /* target world pitch (rad, down positive)         */
    uint8_t  fire;      /* 1 = request fire, 0 = hold fire                 */
    uint8_t  tracking;  /* 1 = target locked, 0 = lost/idle                */
    float    distance;  /* target distance (m)                             */
} rm_gimbal_command_payload_t;

/* MCU -> Host: cmd_id = 0x81, len = 23, total frame = 29 bytes */
typedef struct RM_PACKED
{
    uint32_t mcu_time_ms;
    float    yaw;          /* current world yaw (rad, left/CCW positive)   */
    float    pitch;        /* current world pitch (rad, down positive)     */
    float    roll;         /* current world roll (rad, right-tilt pos)     */
    float    bullet_speed; /* m/s, 0.0f if unknown                         */
    uint8_t  enemy_color;  /* 0=blue, 1=red, 255=both                      */
    uint8_t  mode;         /* auto-aim mode id                             */
    uint8_t  fire_allowed; /* 0=inhibited, 1=allowed                       */
} rm_gimbal_state_euler_payload_t;

/* MCU -> Host (optional): cmd_id = 0x82, len = 27, total frame = 33 bytes */
typedef struct RM_PACKED
{
    uint32_t mcu_time_ms;
    float    qx;
    float    qy;
    float    qz;
    float    qw;
    float    bullet_speed;
    uint8_t  enemy_color;
    uint8_t  mode;
    uint8_t  fire_allowed;
} rm_gimbal_state_quat_payload_t;

/* Host -> MCU: cmd_id = 0x02, len = 14, total frame = 20 bytes
   ROS REP 103 velocity command for CL+DOWN(ATTI) radar navigation mode. */
typedef struct RM_PACKED
{
    float    vx_mps;   /* forward linear velocity (m/s, forward positive)   */
    float    vy_mps;   /* lateral linear velocity (m/s, left positive)      */
    float    wz_rads;  /* yaw angular velocity (rad/s, CCW/left positive)   */
    uint8_t  flags;    /* RM_NAV_FLAG_* bitmask                             */
    uint8_t  reserved; /* set to 0                                          */
} rm_chassis_nav_command_payload_t;

/* MCU -> Host: cmd_id = 0x83, len = 34, total frame = 40 bytes
   100 Hz chassis odometry & radar-mode status feedback (ROS REP 103). */
typedef struct RM_PACKED
{
    uint32_t mcu_time_ms;
    float    vx_mps;             /* measured chassis forward velocity (m/s, fwd +)  */
    float    vy_mps;             /* measured chassis lateral velocity (m/s, left +) */
    float    wz_rads;            /* measured chassis yaw rate (rad/s, CCW/left +)   */
    float    odom_x_m;           /* integrated world X position (m)                 */
    float    odom_y_m;           /* integrated world Y position (m, left +)         */
    float    chassis_yaw_rad;    /* world chassis yaw (rad, CCW/left +)             */
    float    gimbal_rel_yaw_rad; /* gimbal yaw relative to chassis (rad, CCW/left +)*/
    uint8_t  robot_mode;         /* 0=HL,1=NORMAL,2=SPINTOP,3=STANDBY,4=VISION,5=NAV*/
    uint8_t  status_flags;       /* RM_CHASSIS_STATUS_* bitmask                     */
} rm_chassis_state_payload_t;

#if defined(__CC_ARM) || defined(__ARMCC_VERSION) || defined(_MSC_VER)
#pragma pack(pop)
#endif

/* Compile-time wire size verification */
typedef char rm_check_cmd_size_t[(sizeof(rm_gimbal_command_payload_t) == 14U) ? 1 : -1];
typedef char rm_check_euler_size_t[(sizeof(rm_gimbal_state_euler_payload_t) == 23U) ? 1 : -1];
typedef char rm_check_quat_size_t[(sizeof(rm_gimbal_state_quat_payload_t) == 27U) ? 1 : -1];
typedef char rm_check_nav_cmd_size_t[(sizeof(rm_chassis_nav_command_payload_t) == 14U) ? 1 : -1];
typedef char rm_check_ch_state_size_t[(sizeof(rm_chassis_state_payload_t) == 34U) ? 1 : -1];

/* CRC-16/CCITT-FALSE: Poly=0x1021, Init=0xFFFF, RefIn=false, RefOut=false, XorOut=0x0000.
   Self-test: rm_crc16_ccitt_false((const uint8_t *)"123456789", 9) == 0x29B1. */
static inline uint16_t rm_crc16_ccitt_false(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    size_t i;

    for (i = 0U; i < len; ++i)
    {
        uint8_t bit;
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

static inline size_t rm_pack_frame(uint8_t *out, size_t out_cap,
                                   uint8_t cmd_id, uint8_t seq,
                                   const void *payload, uint8_t payload_len)
{
    const size_t total = RM_PROTO_HEADER_SIZE + (size_t)payload_len + RM_PROTO_CRC_SIZE;
    uint16_t crc;

    if (out == NULL || payload_len > RM_PROTO_MAX_PAYLOAD || out_cap < total)
    {
        return 0U;
    }

    out[0] = RM_PROTO_SOF;
    out[1] = cmd_id;
    out[2] = payload_len;
    out[3] = seq;
    if (payload_len > 0U && payload != NULL)
    {
        memcpy(out + RM_PROTO_HEADER_SIZE, payload, payload_len);
    }
    crc = rm_crc16_ccitt_false(out, RM_PROTO_HEADER_SIZE + (size_t)payload_len);
    out[RM_PROTO_HEADER_SIZE + payload_len]      = (uint8_t)(crc & 0xFFU);
    out[RM_PROTO_HEADER_SIZE + payload_len + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    return total;
}

#ifdef __cplusplus
}
#endif

#endif /* STM32_PROTOCOL_H */
