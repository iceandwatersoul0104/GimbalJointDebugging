#ifndef VISION_LINK_H
#define VISION_LINK_H

#include <stdint.h>
#include "stm32_protocol.h"

typedef struct
{
    float    yaw;        /* target world yaw (rad, left positive)  */
    float    pitch;      /* target world pitch (rad, down positive)*/
    float    distance;   /* target distance (m)                    */
    uint8_t  tracking;   /* 1 if locked & online, else 0           */
    uint8_t  fire;       /* Inhibited in this firmware. */
    uint8_t  online;     /* 1 if valid 0x01 received within 200 ms */
    uint32_t last_rx_ms;
    uint32_t valid_cnt;
    uint32_t crc_err_cnt;
    uint32_t idle_cnt;
    uint32_t fault_cnt;
} VisionCommand_t;

typedef struct
{
    float    vx_mps;        /* target forward velocity (m/s, forward positive)   */
    float    vy_mps;        /* target lateral velocity (m/s, left positive)      */
    float    wz_rads;       /* target yaw angular rate (rad/s, CCW/left positive)*/
    uint8_t  enable;        /* 1 if online & RM_NAV_FLAG_ENABLE set              */
    uint8_t  spintop;       /* 1 if RM_NAV_FLAG_SPINTOP set                      */
    uint8_t  frame_chassis; /* 1 = chassis base_link, 0 = gimbal heading frame   */
    uint8_t  online;        /* 1 if valid 0x02 received within 200 ms            */
    uint32_t last_rx_ms;
    uint32_t valid_cnt;
    uint32_t fault_cnt;
} RadarNavCommand_t;

typedef struct
{
    float    vx_gimbal_mps;     /* gimbal-frame forward velocity (m/s, fwd +)    */
    float    vy_gimbal_mps;     /* gimbal-frame left velocity (m/s, left +)      */
    float    chassis_rate_rads; /* independent chassis spin target (rad/s, CCW +)*/
    float    patrol_rate_rads;  /* gimbal inertial yaw rate target (rad/s, CCW +)*/
    uint8_t  flags;             /* RM_SPIN_CMD_* bitmask                         */
    uint8_t  mode;              /* RM_SPIN_MODE_*                                */
    uint8_t  ttl_ms;            /* clamped effective TTL (0..200 ms)             */
    uint8_t  echo_seq;          /* latest accepted valid 0x03 header seq         */
    uint8_t  have_seq;          /* 1 once at least one valid 0x03 was accepted   */
    uint8_t  is_stop;           /* 1 if latest accepted 0x03 is a legal STOP     */
    uint8_t  motion_fresh;      /* 1 if enabled motion within effective TTL      */
    uint8_t  link_online;       /* 1 if any valid 0x03 arrived within 200 ms     */
    uint8_t  cmd_rejected;      /* latched RM_SPIN_FAULT_CMD_REJECTED            */
    uint8_t  proto_conflict;    /* latched RM_SPIN_FAULT_PROTO_CONFLICT          */
    uint32_t last_rx_ms;
    uint32_t valid_cnt;
    uint32_t stop_cnt;          /* increments on each new accepted legal STOP    */
    uint32_t motion_cnt;        /* increments on each new accepted motion 0x03   */
} SpinNavCommand_t;

/* Live diagnostic snapshot readable over SWD (pyOCD). */
typedef struct
{
    uint32_t crc_self_test_ok;
    uint32_t rx_bytes;
    uint32_t rx_valid_cnt;
    uint32_t rx_crc_err_cnt;
    uint32_t tx_ok_cnt;
    uint32_t tx_busy_cnt;
    uint32_t tx_fail_cnt;
    uint8_t  rx_online;
    uint8_t  rx_tracking;
    uint8_t  imu_online;
    uint8_t  pitch_online;
    uint8_t  yaw_online;
    uint8_t  track_active;
    uint16_t pitch_enc_raw;
    uint16_t yaw_enc_raw;
    float    state_yaw_rad;
    float    state_pitch_rad;
    float    state_roll_rad;
    float    cmd_yaw_rad;
    float    cmd_pitch_rad;
    int16_t  pitch_cmd_out;
    uint16_t yaw_target_raw;
    uint32_t nav_rx_valid_cnt;
    uint32_t nav_tx_ok_cnt;
    uint8_t  nav_online;
    uint8_t  nav_active;
    uint8_t  nav_flags;
    float    nav_cmd_vx;
    float    nav_cmd_vy;
    float    nav_cmd_wz;
    uint32_t spin_rx_valid_cnt;
    uint32_t spin_tx_ok_cnt;
    uint16_t spin_faults;
    uint8_t  spin_mode;
    uint8_t  spin_echo_seq;
} VisionDebug_t;

extern volatile VisionDebug_t dbg_vision;

void    VisionLink_Init(void);
void    VisionLink_InvalidateCommand(void);
void    VisionLink_FeedRx(const uint8_t *data, uint32_t len, uint32_t now_ms);
void    VisionLink_GetCommand(VisionCommand_t *out);
void    VisionLink_GetRadarNavCommand(RadarNavCommand_t *out);
void    VisionLink_GetSpinNavCommand(SpinNavCommand_t *out);
uint8_t VisionLink_SendState(float yaw_rad, float pitch_rad, float roll_rad, uint32_t now_ms);
uint8_t VisionLink_SendChassisState(const rm_chassis_state_payload_t *state);
uint8_t VisionLink_SendSpinState(const rm_spin_state_t *state);
uint8_t VisionLink_SendSpinAndChassis(const rm_spin_state_t *spin,
                                      const rm_chassis_state_payload_t *chassis);

#endif /* VISION_LINK_H */
