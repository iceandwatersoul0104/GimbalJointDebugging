#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* Low-speed chassis commissioning build. Set 0 to collect
   CAN1 and DBUS diagnostics with wheel output inhibited. */
#define CHASSIS_DRIVE_ENABLE 1U

/* Enabled only in the isolated firmware built by the host PI search tool. */
#define CHASSIS_PI_TUNING_ENABLE 0U

/* 1 = upper two switch bits, 2 = lower two switch bits, 0 = unverified. */
#define CHASSIS_MODE_SWITCH 1U           /* CL measured on the high DBUS switch field. */

/* Right DBUS switch (switch_low) sub-modes when left switch is in CL:
   1 = UP   : normal manual drive + 360-deg IMU-stabilized Big Yaw
   3 = MID  : full-speed spintop drive + 360-deg IMU-stabilized Big Yaw
   2 = DOWN : USB radar autonomous chassis control (ATTI, cmd_id 0x02) + IMU Big Yaw */
#define CHASSIS_SUBMODE_UP   1U
#define CHASSIS_SUBMODE_MID  3U
#define CHASSIS_SUBMODE_DOWN 2U

/* Spintop (小陀螺) & 360-deg IMU Big Yaw LQR + PID + Hardware MIT parameters.
   Tuned for >65 deg phase margin with measured Hipnuc HI14R2 50ms yaw / 58ms gyro delay. */
#define CHASSIS_SPINTOP_TURN              1.00f  /* 1.0 = full max stick turn speed      */
#define CHASSIS_IMU_YAW_KP                4.6f   /* Outer LQR/P world yaw gain -> rad/s  */
#define CHASSIS_IMU_YAW_KI                1.0f   /* Middle PID world yaw integral        */
#define CHASSIS_IMU_YAW_I_LIMIT           0.65f  /* World yaw integral clamp (rad/s)     */
#define CHASSIS_IMU_YAW_GYRO_KD           0.06f  /* Outer LQR time-aligned gyro damping  */
#define CHASSIS_IMU_YAW_MIT_KP            0.0f   /* Keep 0: avoids 100Hz pos staircase!  */
#define CHASSIS_IMU_YAW_MIT_KD            3.35f  /* Stiff, silent J8006 20kHz MIT vel Kd */
#define CHASSIS_IMU_YAW_FF_DRAG_NM        0.12f  /* Smooth slip-ring drag torque FF (Nm) */
#define CHASSIS_IMU_YAW_MAX_TORQUE_NM     1.2f   /* Safe Damiao MIT torque FF clamp (Nm) */
#define CHASSIS_IMU_YAW_MAX_RAD_S         12.0f  /* Max commanded Big Yaw shaft rad/s    */
#define CHASSIS_IMU_YAW_SLIP_TAU_S        0.140f /* 140ms LPF on delay-matched wheel slip*/
#define CHASSIS_WHEEL_TURN_RADS_PER_RPM   0.00180f /* Identified chassis rad/s per turn RPM */
#define CHASSIS_IMU_YAW_DELAY_MS          50U    /* Measured HI91 Euler yaw lag (ms)     */
#define CHASSIS_IMU_GYRO_DELAY_MS         58U    /* Measured HI91 gyro Z lag vs CAN (ms) */

/* DM J8006-2EC V1.1. The motor ID and CAN feedback arbitration ID are separate. */
#define CHASSIS_YAW_MOTOR_ID 5U
#define CHASSIS_YAW_FEEDBACK_ID 0x005U     /* Measured on this chassis. */
#define CHASSIS_YAW_FORWARD_RAW 39772UL    /* Measured after aligning with the chassis front. */
#define CHASSIS_YAW_POSITION_MAX_RAD 12.5f /* ARBATOS model value. */
#define CHASSIS_YAW_SIGN (-1)              /* Encoder sign in the wheel mix frame. */
#define CHASSIS_YAW_QUERY_MS 10U

/* Camera / Gimbal Big Yaw pan via CH1 (360-deg unlimited, positive CH1 turns left). */
#define CHASSIS_CAMERA_YAW_ENABLE 1U
#define CHASSIS_CAMERA_YAW_CHANNEL 1U
#define CHASSIS_CAMERA_YAW_UP_SIGN 1.0f
#define CHASSIS_CAMERA_YAW_SPEED_RAD_S 2.20f /* ~126 deg/s responsive 360-deg pan */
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

/* Chassis 3-Layer (Outer LQR + Middle PID + Inner MIT) default parameters
   (RPM is C620 rotor speed before 19.2:1 reduction; current units: 16384 = 20 A). */
#define CHASSIS_MAX_ROTOR_RPM 5200.0f
#define CHASSIS_MAX_TRANSLATE_ROTOR_RPM 2700.0f
#define CHASSIS_SPINTOP_ROTOR_RPM 2750.0f
#define CHASSIS_SPINTOP_TARGET_RAD_S 7.0f
#define CHASSIS_CMD_ACCEL_RPM_PER_S 9500.0f
#define CHASSIS_WHEEL_TARGET_SLEW_RPM_PER_S 30000.0f
#define CHASSIS_MAX_CURRENT 8000.0f
/* Inner M3508 1 kHz MIT Impedance Layer (tau = Kp_mit*(p_des-p) + Kd_mit*(w_des-w) + tau_ff) */
#define CHASSIS_WHEEL_MIT_KP 380.0f             /* Rotor phase stiffness (current / rad)  */
#define CHASSIS_WHEEL_MIT_KD 56.4f              /* Rotor omega damping (current / (rad/s))*/
#define CHASSIS_WHEEL_MIT_POS_WINDOW_RAD 1.6f   /* Elastic rotor phase clamp (rad)        */
#define CHASSIS_WHEEL_MIT_VISCOUS_FF 0.08f      /* Viscous / back-EMF FF (current / RPM)  */
/* Middle Disturbance-Observer PID Layer (feeds residual disturbance torque into MIT tau_ff) */
#define CHASSIS_WHEEL_KP 2.30f
#define CHASSIS_WHEEL_KI 34.0f
#define CHASSIS_WHEEL_KD 0.035f
#define CHASSIS_WHEEL_ACCEL_FF 0.12f
#define CHASSIS_WHEEL_I_LIMIT 3200.0f
/* Ground-load Coulomb friction feedforward. */
#define CHASSIS_WHEEL_FEEDFORWARD_CURRENT 650.0f
#define CHASSIS_WHEEL_FEEDFORWARD_FULL_RPM 60.0f
#define CHASSIS_WHEEL_CURRENT_RISE_RATE 60000.0f
#define CHASSIS_WHEEL_CURRENT_RELEASE_RATE 90000.0f
#define CHASSIS_WHEEL_OVERSPEED_MARGIN_RPM 400.0f
#define CHASSIS_STICK_DEADZONE 25

/* Outer Chassis State-Space LQR gains (heading hold & spintop rate + phase-lead). */
#define CHASSIS_LQR_YAW_KP_RPM_PER_RAD 1950.0f
#define CHASSIS_LQR_OMEGA_KD_RPM_PER_RADS 225.0f
#define CHASSIS_LQR_MAX_CORR_RPM 950.0f
#define CHASSIS_SPINTOP_PHASE_LEAD_S 0.0185f

/* Neutral braking is only active following an armed drive command. */
#define CHASSIS_BRAKE_KP 2.6f
#define CHASSIS_BRAKE_MAX_CURRENT 4500.0f
#define CHASSIS_BRAKE_CURRENT_RISE_RATE 35000.0f
#define CHASSIS_BRAKE_END_RPM 70.0f
#define CHASSIS_BRAKE_TIMEOUT_MS 1000U

/* A loaded wheel with little speed must stop the entire chassis. */
#define CHASSIS_STALL_TARGET_RPM 350.0f
#define CHASSIS_STALL_SPEED_RPM 100.0f
#define CHASSIS_STALL_CURRENT 1600.0f
#define CHASSIS_STALL_TIMEOUT_MS 400U
#define CHASSIS_CONTROL_GAP_MS 20U

#endif
