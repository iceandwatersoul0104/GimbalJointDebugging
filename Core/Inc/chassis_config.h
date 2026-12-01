#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* Low-speed chassis commissioning build. Set 0 to collect
   CAN1 and DBUS diagnostics with wheel output inhibited. */
#define CHASSIS_DRIVE_ENABLE 1U

/* Enabled only in the isolated firmware built by the host PI search tool. */
#define CHASSIS_PI_TUNING_ENABLE 0U

/* 1 = upper two switch bits, 2 = lower two switch bits, 0 = unverified. */
#define CHASSIS_MODE_SWITCH 1U           /* CL measured on the high DBUS switch field. */

/* DM J8006-2EC V1.1. The motor ID and CAN feedback arbitration ID are separate. */
#define CHASSIS_YAW_MOTOR_ID 5U
#define CHASSIS_YAW_FEEDBACK_ID 0x005U     /* Measured on this chassis. */
#define CHASSIS_YAW_FORWARD_RAW 39772UL    /* Measured after aligning with the chassis front. */
#define CHASSIS_YAW_POSITION_MAX_RAD 12.5f /* ARBATOS model value. */
#define CHASSIS_YAW_SIGN (-1)              /* Encoder sign in the wheel mix frame. */
#define CHASSIS_YAW_QUERY_MS 10U

/* Camera pan. A positive CH1 requests left in the chassis frame. */
#define CHASSIS_CAMERA_YAW_ENABLE 1U
#define CHASSIS_CAMERA_YAW_CHANNEL 1U
#define CHASSIS_CAMERA_YAW_UP_SIGN 1.0f
#define CHASSIS_CAMERA_YAW_SPEED_RAD_S 0.20f
#define CHASSIS_CAMERA_YAW_TRAVEL_RAD 0.2617994f  /* +/-15 degrees from the parked position. */
#define CHASSIS_CAMERA_YAW_LEAD_RAD 0.075f
#define CHASSIS_CAMERA_YAW_KP 35.0f
#define CHASSIS_CAMERA_YAW_KD 2.0f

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

/* Chassis parameters. RPM is the C620 speed feedback before reduction.
   Command units are raw C620 current units. */
#define CHASSIS_MAX_ROTOR_RPM 1800.0f
#define CHASSIS_WHEEL_TARGET_SLEW_RPM_PER_S 3600.0f
#define CHASSIS_MAX_CURRENT 3400.0f
#define CHASSIS_WHEEL_KP 2.1f
#define CHASSIS_WHEEL_KI 1.8f
#define CHASSIS_WHEEL_I_LIMIT 1100.0f
/* Initial ground-load feedforward, based on recorded rolling current. */
#define CHASSIS_WHEEL_FEEDFORWARD_CURRENT 700.0f
#define CHASSIS_WHEEL_FEEDFORWARD_FULL_RPM 80.0f
#define CHASSIS_WHEEL_CURRENT_RISE_RATE 5000.0f
#define CHASSIS_WHEEL_CURRENT_RELEASE_RATE 12000.0f
#define CHASSIS_WHEEL_OVERSPEED_MARGIN_RPM 180.0f
#define CHASSIS_STICK_DEADZONE 25

/* Neutral braking is only active following an armed drive command. */
#define CHASSIS_BRAKE_KP 1.7f
#define CHASSIS_BRAKE_MAX_CURRENT 2000.0f
#define CHASSIS_BRAKE_CURRENT_RISE_RATE 11000.0f
#define CHASSIS_BRAKE_END_RPM 70.0f
#define CHASSIS_BRAKE_TIMEOUT_MS 1000U

/* A loaded wheel with little speed must stop the entire chassis. */
#define CHASSIS_STALL_TARGET_RPM 350.0f
#define CHASSIS_STALL_SPEED_RPM 100.0f
#define CHASSIS_STALL_CURRENT 1600.0f
#define CHASSIS_STALL_TIMEOUT_MS 400U
#define CHASSIS_CONTROL_GAP_MS 20U

#endif
