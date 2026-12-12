#ifndef DEBUG_LINK_H
#define DEBUG_LINK_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DEBUG_LINK_MAGIC            0x5AA5U
#define DEBUG_LINK_VERSION_V3       3U
#define DEBUG_LINK_VERSION_V4       4U
#define DEBUG_LINK_CMD_VERSION      0x81U
#define DEBUG_LINK_PCMD_VERSION     0x82U

#define DEBUG_LINK_BAUD_RATE        921600U
#define DEBUG_LINK_DEFAULT_RATE_HZ  100U
#define DEBUG_LINK_MAX_RATE_HZ      250U

/* Fixed 12B downlink commands (version = 0x81, used by imgui_monitor) */
#define DEBUG_CMD_PING              1U
#define DEBUG_CMD_SET_RATE_HZ       2U
#define DEBUG_CMD_RESET_ODOM        3U
#define DEBUG_CMD_RESET_STATS       4U

/* Variable-payload downlink commands (version = 0x82, used by LQR auto-tuner & MCP) */
#define DEBUG_PCMD_STOP_ABORT       0x10U
#define DEBUG_PCMD_SET_TUNE_PARAMS  0x11U
#define DEBUG_PCMD_RESET_DEFAULT    0x12U
#define DEBUG_PCMD_RUN_MANEUVER     0x13U

/* Bounded autonomous test maneuvers (zero-net-displacement safe ground tests) */
#define DEBUG_MANEUVER_STOP               0U
#define DEBUG_MANEUVER_STRAIGHT_ROUNDTRIP 1U
#define DEBUG_MANEUVER_TURN_ROUNDTRIP     2U
#define DEBUG_MANEUVER_SPINTOP_ROUNDTRIP  3U
#define DEBUG_MANEUVER_PULSE              4U
#define DEBUG_MANEUVER_STRAFE_ROUNDTRIP   5U

/* Action flags consumed by ChassisControl_Task */
#define DEBUG_ACTION_RESET_ODOM     (1U << 0)
#define DEBUG_ACTION_RESET_STATS    (1U << 1)
#define DEBUG_ACTION_TUNE_UPDATED   (1U << 2)
#define DEBUG_ACTION_TUNE_DEFAULT   (1U << 3)
#define DEBUG_ACTION_MANEUVER_NEW   (1U << 4)
#define DEBUG_ACTION_MANEUVER_ABORT (1U << 5)

/* Robot mode enum reported in DebugWireExtV4_t.robot_mode */
#define DEBUG_ROBOT_MODE_HL_SAFE    0U
#define DEBUG_ROBOT_MODE_NORMAL_IMU 1U
#define DEBUG_ROBOT_MODE_SPINTOP    2U
#define DEBUG_ROBOT_MODE_STANDBY    3U
#define DEBUG_ROBOT_MODE_VISION     4U
#define DEBUG_ROBOT_MODE_RADAR_NAV  5U

#if defined(__CC_ARM) || defined(__ARMCC_VERSION) || defined(_MSC_VER)
#pragma pack(push, 1)
#define DEBUG_PACKED
#else
#define DEBUG_PACKED __attribute__((packed))
#endif

typedef struct DEBUG_PACKED
{
    float target_rpm;
    float wheel_rpm;
    int16_t rotor_rpm;
    int16_t output_current;
    int16_t torque_current;
    uint16_t rotor_angle;
    uint8_t temperature;
    uint8_t online;
} DebugWireMotor_t;

typedef struct DEBUG_PACKED
{
    float gyro_dps[3];
    float accel_mps2[3];
    float yaw_deg;
    float yaw_rate_dps;
    float temperature_c;
    uint32_t sample_count;
    uint32_t error_count;
    uint8_t online;
    uint8_t calibrated;
} DebugWireImu_t;

typedef struct DEBUG_PACKED
{
    float relative_angle_rad;
    float position_rad;
    float velocity_rps;
    float torque_nm;
    float target_angle_rad;
    float target_rate_rps;
    float requested_rate_rps;
    float angle_rad;
    uint32_t mos_temperature;
    uint32_t coil_temperature;
    uint32_t fault_mask;
    uint32_t motor_state;
    uint8_t control_state;
    uint8_t enabled;
    uint8_t online;
    uint8_t position_valid;
} DebugWireYaw_t;

typedef struct DEBUG_PACKED
{
    int16_t channel[5];
    uint32_t frame_count;
    uint32_t invalid_frame_count;
    uint32_t uart_error_count;
    uint8_t switch_position[2];
    uint8_t online;
} DebugWireRc_t;

typedef struct DEBUG_PACKED
{
    float forward_mps;
    float right_mps;
    float x_m;
    float y_m;
    float heading_rad;
    float distance_m;
    float speed_scale;
    float heading_error_deg;
    float heading_correction_rpm;
    uint32_t active_mask;
    uint32_t control_mode;
} DebugWireChassis_t;

typedef struct DEBUG_PACKED
{
    uint32_t tx_count;
    uint32_t tx_error_count;
    uint32_t rx_count;
    uint32_t rx_error_count;
    uint32_t rx_lost_count;
} DebugWireCan_t;

typedef struct DEBUG_PACKED
{
    uint16_t rotor_angle;
    int16_t rotor_rpm;
    int16_t torque_current_raw;
    uint8_t temperature;
    uint8_t online;
    uint32_t last_feedback_ms;
    uint32_t rx_count;
} DebugWireGm6020_t;

/* V4 extension (52 bytes): Pitch closed-loop + USB Vision auto-aim + UART7 bidirectional ack */
typedef struct DEBUG_PACKED
{
    float world_pitch_rad;
    float enc_pitch_rad;
    float target_pitch_rad;
    float world_roll_rad;
    float vision_cmd_yaw_rad;
    float vision_cmd_pitch_rad;
    float vision_distance_m;
    uint32_t vision_rx_valid_cnt;
    uint32_t vision_tx_ok_cnt;
    int16_t pitch_cmd_out;
    uint16_t vision_rx_crc_err;
    uint16_t report_rate_hz;
    uint16_t rx_cmd_count;
    uint16_t last_rx_seq;
    uint16_t rx_crc_errors;
    uint8_t vision_online;
    uint8_t vision_tracking;
    uint8_t vision_track_active;
    uint8_t robot_mode;
} DebugWireExtV4_t;

/* Full V4 uplink telemetry frame (372 bytes; bytes 0..317 match V3 layout identically) */
typedef struct DEBUG_PACKED
{
    uint16_t magic;
    uint8_t version;
    uint16_t size;
    uint32_t sequence;
    uint32_t tick_ms;
    DebugWireMotor_t motor[4];
    DebugWireImu_t imu;
    DebugWireYaw_t yaw;
    DebugWireRc_t rc;
    DebugWireChassis_t chassis;
    DebugWireCan_t can;
    uint32_t dropped_frames;
    uint8_t m3508_enabled;
    uint8_t sbus_control_enabled;
    uint8_t yaw_enabled;
    uint8_t usb_ready;
    uint16_t yaw_position_raw;
    uint16_t yaw_velocity_raw;
    uint16_t yaw_torque_raw;
    DebugWireGm6020_t gm6020[2];
    DebugWireExtV4_t ext;
    uint16_t crc16;
} DebugWireFrameV4_t;

/* Compact 12-byte downlink command frame (Host -> MCU UART7 RX, version = 0x81) */
typedef struct DEBUG_PACKED
{
    uint16_t magic;
    uint8_t version;
    uint8_t cmd_id;
    uint16_t seq;
    uint32_t param;
    uint16_t crc16;
} DebugWireCmd_t;

/* Variable-payload downlink command header (Host -> MCU UART7 RX, version = 0x82) */
typedef struct DEBUG_PACKED
{
    uint16_t magic;
    uint8_t version;
    uint8_t cmd_id;
    uint16_t size;
    uint16_t seq;
} DebugWirePayloadHdr_t;

/* Hot-swappable 3-Layer (Outer LQR + Middle PID + Inner MIT) parameters (76 bytes) */
typedef struct DEBUG_PACKED
{
    float wheel_kp;
    float wheel_ki;
    float wheel_kd;
    float wheel_ff_current;
    float wheel_max_current;
    float imu_yaw_kp;
    float imu_yaw_ki;
    float imu_yaw_kd;
    float lqr_yaw_kp;
    float lqr_omega_kd;
    float spintop_lead_s;
    float max_wheel_rpm;
    float max_translate_rpm;
    float spintop_base_rpm;
    float spintop_target_rads;
    /* Inner MIT Impedance Layer parameters (4x M3508 + Damiao Big Yaw) */
    float wheel_mit_kp;      /* M3508 MIT rotor angle spring stiffness (current / rad)    */
    float wheel_mit_kd;      /* M3508 MIT rotor omega damping (current / (rad/s))         */
    float yaw_mit_kp;        /* Damiao MIT inner local position stiffness (0..50)         */
    float yaw_mit_kd;        /* Damiao MIT inner velocity damping (0.5..5.0)              */
} DebugTuneParams_t;

/* Bounded autonomous ground maneuver request (20 bytes) */
typedef struct DEBUG_PACKED
{
    uint8_t type;
    uint8_t spintop;
    uint16_t leg_ms;
    float vx_norm;
    float vy_norm;
    float wz_norm;
    float fence_m;
} DebugManeuverCmd_t;

/* Live zero-halt SWD RAM command mailbox (dual-redundant backup for UART7 RX) */
#define DEBUG_SWD_MAILBOX_MAGIC 0x5AA5BEEFU
typedef struct
{
    uint32_t magic;
    uint32_t req_seq;
    uint32_t ack_seq;
    uint32_t cmd_id;
    DebugTuneParams_t tune;
    DebugManeuverCmd_t maneuver;
} DebugSwdMailbox_t;

extern volatile DebugSwdMailbox_t g_dbg_mailbox;

#if defined(__CC_ARM) || defined(__ARMCC_VERSION) || defined(_MSC_VER)
#pragma pack(pop)
#endif

typedef char dbg_chk_motor_t[(sizeof(DebugWireMotor_t) == 18U) ? 1 : -1];
typedef char dbg_chk_imu_t[(sizeof(DebugWireImu_t) == 46U) ? 1 : -1];
typedef char dbg_chk_yaw_t[(sizeof(DebugWireYaw_t) == 52U) ? 1 : -1];
typedef char dbg_chk_rc_t[(sizeof(DebugWireRc_t) == 25U) ? 1 : -1];
typedef char dbg_chk_chassis_t[(sizeof(DebugWireChassis_t) == 44U) ? 1 : -1];
typedef char dbg_chk_can_t[(sizeof(DebugWireCan_t) == 20U) ? 1 : -1];
typedef char dbg_chk_gm6020_t[(sizeof(DebugWireGm6020_t) == 16U) ? 1 : -1];
typedef char dbg_chk_extv4_t[(sizeof(DebugWireExtV4_t) == 52U) ? 1 : -1];
typedef char dbg_chk_framev4_t[(sizeof(DebugWireFrameV4_t) == 372U) ? 1 : -1];
typedef char dbg_chk_cmd_t[(sizeof(DebugWireCmd_t) == 12U) ? 1 : -1];
typedef char dbg_chk_phdr_t[(sizeof(DebugWirePayloadHdr_t) == 8U) ? 1 : -1];
typedef char dbg_chk_tune_t[(sizeof(DebugTuneParams_t) == 76U) ? 1 : -1];
typedef char dbg_chk_man_t[(sizeof(DebugManeuverCmd_t) == 20U) ? 1 : -1];

void DebugLink_Init(void);
uint8_t DebugLink_IsReady(void);
uint8_t DebugLink_ShouldPublish(uint32_t now_ms);
uint8_t DebugLink_ConsumeActions(void);
void DebugLink_GetTuneParams(DebugTuneParams_t *out);
void DebugLink_GetManeuverCmd(DebugManeuverCmd_t *out);
uint8_t DebugLink_PublishFrame(DebugWireFrameV4_t *frame);
void UART7_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* DEBUG_LINK_H */
