#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* Low-speed chassis commissioning build. Set 0 to collect
   CAN1 and DBUS diagnostics with wheel output inhibited. */
#define CHASSIS_DRIVE_ENABLE 1U

/* 1 = upper two switch bits, 2 = lower two switch bits, 0 = unverified. */
#define CHASSIS_MODE_SWITCH 1U           /* CL measured on the high DBUS switch field. */

/* DM J8006-2EC V1.1. The motor ID and CAN feedback arbitration ID are separate. */
#define CHASSIS_YAW_MOTOR_ID 5U
#define CHASSIS_YAW_FEEDBACK_ID 0x005U     /* Measured on this chassis. */
#define CHASSIS_YAW_FORWARD_RAW 39772UL    /* Measured after aligning with the chassis front. */
#define CHASSIS_YAW_POSITION_MAX_RAD 12.5f /* ARBATOS model value. */
#define CHASSIS_YAW_SIGN 1                 /* Measured: counts increase toward chassis left. */
#define CHASSIS_YAW_QUERY_MS 10U

/* Each row: C620 node number, forward gain, left gain, left-rotation gain.
   Numbering here uses the ESC's ID (1..4), not its CAN feedback ID.
   Gains include the sign of the installed wheel; positive RPM follows CAN.
   Rows are left front, right front, left rear, right rear. Uses the
   SENTINEL-M Mecanum mix with each row multiplied by its motor direction. */
#define CHASSIS_WHEEL_MAP { \
    {2U,  1.0f, -1.0f, -1.0f}, \
    {1U, -1.0f, -1.0f, -1.0f}, \
    {3U,  1.0f,  1.0f, -1.0f}, \
    {4U, -1.0f,  1.0f, -1.0f}  \
}

/* DT7 with Mode 2 stick layout. Signs are relative to the DBUS readings. */
#define CHASSIS_FORWARD_CHANNEL 3U
#define CHASSIS_FORWARD_SIGN 1.0f
#define CHASSIS_LEFT_CHANNEL 2U
#define CHASSIS_LEFT_SIGN (-1.0f)
#define CHASSIS_TURN_CHANNEL 0U
#define CHASSIS_TURN_SIGN (-1.0f)

/* Initial bench parameters. RPM is the C620 speed feedback before reduction.
   Command units are raw C620 current units. */
#define CHASSIS_MAX_ROTOR_RPM 300.0f
#define CHASSIS_MAX_CURRENT 3400.0f
#define CHASSIS_WHEEL_KP 2.0f
/* At standstill, Ki times the speed limit must stay below the 2200 units/s slew. */
#define CHASSIS_WHEEL_KI 2.0f
#define CHASSIS_WHEEL_I_LIMIT CHASSIS_MAX_CURRENT
/* Initial ground-load feedforward, based on recorded rolling current. */
#define CHASSIS_WHEEL_FEEDFORWARD_CURRENT 700.0f
#define CHASSIS_WHEEL_FEEDFORWARD_FULL_RPM 80.0f
#define CHASSIS_WHEEL_CURRENT_RELEASE_RATE 12000.0f
#define CHASSIS_WHEEL_OVERSPEED_MARGIN_RPM 180.0f
#define CHASSIS_STICK_DEADZONE 25

#endif
