#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* Keep at 0 until the ESC and encoder protocols and the physical mapping
   below have been checked. CAN1 and DBUS diagnostics are always available. */
#define CHASSIS_DRIVE_ENABLE 0U

/* 1 = upper two switch bits, 2 = lower two switch bits, 0 = unverified. */
#define CHASSIS_MODE_SWITCH 0U

/* Verified single-turn encoder feedback for the CAN1 large yaw axis. */
#define CHASSIS_YAW_FEEDBACK_ID 0U
#define CHASSIS_YAW_FORWARD_COUNT 8192U  /* Set 0..8191 when yaw faces chassis front. */
#define CHASSIS_YAW_SIGN 0              /* +1 if rising counts turn left, -1 if right. */

/* Each row: C620 node number, forward gain, left gain, left-rotation gain.
   Numbering here uses the ESC's ID (1..4), not its CAN feedback ID.
   Gains include the sign of the installed wheel; positive RPM follows CAN.
   Rows are left front, right front, left rear, right rear. */
#define CHASSIS_WHEEL_MAP { \
    {0U, 0.0f, 0.0f, 0.0f}, \
    {0U, 0.0f, 0.0f, 0.0f}, \
    {0U, 0.0f, 0.0f, 0.0f}, \
    {0U, 0.0f, 0.0f, 0.0f}  \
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
#define CHASSIS_MAX_ROTOR_RPM 1500.0f
#define CHASSIS_MAX_CURRENT 1600.0f
#define CHASSIS_WHEEL_KP 1.0f
#define CHASSIS_WHEEL_KI 4.0f
#define CHASSIS_WHEEL_I_LIMIT 800.0f
#define CHASSIS_STICK_DEADZONE 25

#endif
