#ifndef CHASSIS_LINK_H
#define CHASSIS_LINK_H

#include <stdint.h>

#define CHASSIS_CAN_NODES 16U
#define CHASSIS_CAN_TIMEOUT_MS 150U
#define CHASSIS_REMOTE_TIMEOUT_MS 150U
#define CHASSIS_REMOTE_STICK_MAX 660
#define CHASSIS_REMOTE_SWITCH_MID 3U
#define CHASSIS_LINK_CAN_READY 1U
#define CHASSIS_LINK_REMOTE_READY 2U

typedef struct
{
    int16_t channels[4];
    int16_t wheel;
    uint8_t switch_high;
    uint8_t switch_low;
    uint8_t online;
    uint32_t frames;
    uint32_t rejected;
    uint32_t uart_errors;
    uint32_t stop_frames;
} ChassisRemote_t;

typedef struct
{
    uint32_t tx_count;
    uint32_t tx_error_count;
    uint32_t rx_count;
    uint32_t rx_error_count;
    uint32_t rx_lost_count;
} ChassisCanStats_t;

typedef struct
{
    uint16_t id;
    uint8_t len;
    uint8_t data[8];
    uint32_t frames;
    uint32_t last_tick;
} ChassisCanFrame_t;

typedef struct
{
    uint16_t feedback_id;
    uint16_t position_raw;
    uint16_t velocity_raw;
    uint16_t torque_raw;
    uint8_t status;
    uint8_t mos_temp;
    uint8_t coil_temp;
    uint32_t last_tick;
    float velocity_rads;
    float torque_nm;
} ChassisYawFeedback_t;

void ChassisLink_Init(void);
void ChassisLink_PollCan(void);
void ChassisLink_UartIrq(void);

/* Decode the four centered DR16 stick channels and the two raw switches. */
uint8_t ChassisLink_DecodeRemote(const uint8_t *data, uint16_t len, ChassisRemote_t *out);
void ChassisLink_GetRemote(ChassisRemote_t *out);
uint8_t ChassisLink_GetCanNodes(ChassisCanFrame_t out[CHASSIS_CAN_NODES]);
uint8_t ChassisLink_FindCanNode(uint16_t id, ChassisCanFrame_t *out);
uint8_t ChassisLink_GetYaw(ChassisYawFeedback_t *out);
void ChassisLink_RequestYaw(void);
uint8_t ChassisLink_CameraYawReady(uint32_t now);
uint8_t ChassisLink_CameraYawTxComplete(void);
uint8_t ChassisLink_CameraYawTxFailed(uint32_t now);
uint8_t ChassisLink_SetCameraYawEnabled(uint8_t enabled);
uint8_t ChassisLink_SendCameraYawPosition(uint16_t position_raw);
uint8_t ChassisLink_SendCameraYawVelocity(float velocity_rads, float kd);
uint8_t ChassisLink_SendCameraYawMit(float pos_rad, float velocity_rads,
                                     float kp, float kd, float torque_ff_nm);
uint8_t ChassisLink_GetReady(void);
uint8_t ChassisLink_CanBusOff(void);
void ChassisLink_GetCanStats(ChassisCanStats_t *out);
void ChassisLink_ResetStats(void);

/* The C620 command group for wheels assigned IDs 1 through 4. */
uint8_t ChassisLink_SendWheels(const uint8_t payload[8], uint8_t stop);
uint8_t ChassisLink_WheelStopConfirmed(void);
uint8_t ChassisLink_WheelTxFailed(uint32_t now);

#endif
