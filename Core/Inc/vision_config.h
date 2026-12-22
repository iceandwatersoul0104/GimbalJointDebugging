#ifndef VISION_CONFIG_H
#define VISION_CONFIG_H

/* 1 = USB-C runs binary vision protocol (STM32_PROTOCOL_SPEC.md).
   0 = USB-C runs legacy ASCII diagnostic console (USB_CDC.md). */
#define VISION_USB_PROTOCOL_ENABLE          1U

/* Safety gate for closed-loop gimbal tracking in OFF switch mode.
   Keep 0 during initial read-only bring-up (steps 1-3 of STM32_PROTOCOL_SPEC.md)
   to verify 0x81 state directions and 0x01 command reception before enabling
   motor output. Set 1 once directions and limits are verified. */
#define VISION_TRACK_MOTOR_ENABLE           1U

/* Temporary bench motion test in OFF switch mode (ignores host 0x01 when 1).
   Keep 0 for normal host vision tracking. */
#define VISION_SELF_TEST_MOVE_ENABLE        0U
#define VISION_SELF_TEST_YAW_DELTA_RAD      (60.0f * 3.14159265f / 180.0f)
#define VISION_SELF_TEST_PITCH_DELTA_RAD    (-30.0f * 3.14159265f / 180.0f)
#define VISION_SELF_TEST_YAW_SPEED_RAD_S    1.20f /* ~69 deg/s */
#define VISION_SELF_TEST_PITCH_SPEED_RAD_S  0.70f /* ~40 deg/s */

/* Remote switch_high values (verified: CL=3, HL=2, OFF=1).
   HL  (2): safe mode, zero output and both onboard motor supplies off.
   CL  (3): chassis drive + manual big yaw.
   OFF (1): chassis stopped, gimbal vision tracking active. */
#define VISION_REMOTE_SWITCH_OFF            1U
#define VISION_REMOTE_SWITCH_HL             2U

/* Timing (ms) */
#define VISION_TX_PERIOD_MS                 4U    /* 250 Hz state report (spec: 200..500 Hz) */
#define VISION_RX_TIMEOUT_MS                200U  /* spec: >200 ms without valid 0x01 -> stop */
#define VISION_IMU_TIMEOUT_MS               100U
/* Radar autonomous chassis navigation (USB-C V1 0x02 / V2 0x03 RX, 0x83 100Hz & 0x84 250Hz TX). */
#define RADAR_NAV_TX_PERIOD_MS              10U   /* 100 Hz chassis odom/status feedback (0x83) */
#define RADAR_SPIN_TX_PERIOD_MS             4U    /* 250 Hz high-rate spin/yaw feedback (0x84)  */
#define RADAR_NAV_RX_TIMEOUT_MS             200U  /* V1 max timeout & V2 upper bound on ttl_ms  */
#define RADAR_PROTO_CONFLICT_WINDOW_MS      500U  /* V1(0x02) vs V2(0x03) mutual exclusion window*/
#define RADAR_NAV_RX_MAX_VEL_MPS            5.0f  /* sanity reject limit (m/s)                  */
#define RADAR_NAV_RX_MAX_OMEGA_RADS         15.0f /* sanity reject limit (rad/s)                */
/* The host may unwrap yaw around the MCU's [-pi, pi] angle by up to another pi. */
#define VISION_RX_YAW_MAX_ABS_RAD            6.284f
#define VISION_RX_PITCH_MAX_ABS_RAD          3.142f

/* Static state fields for pure-tracking bring-up (spec section 4) */
#define VISION_BULLET_SPEED_MPS             0.0f
#define VISION_ENEMY_COLOR                  255U  /* RM_COLOR_UNKNOWN: detect both red & blue */
#define VISION_MODE_ID                      1U
#define VISION_FIRE_ALLOWED                 0U

/* ---- Coordinate & sign mapping to ROS REP 103 (centralized here!) ----
   Spec:
     yaw   : left (CCW from above) positive (rad)
     pitch : down positive, up negative (rad)
     roll  : right tilt positive (rad)
   IMU is mounted on the Yaw base (rotates with Yaw, does NOT pitch with camera),
   so world pitch is fused as:
     world_pitch = VISION_IMU_PITCH_SIGN * imu_pitch_rad
                 + VISION_PITCH_ENC_SIGN * pitch_encoder_rel_rad
*/
#define VISION_IMU_YAW_SIGN                 (1.0f)
#define VISION_IMU_PITCH_SIGN               (1.0f)
#define VISION_IMU_ROLL_SIGN                (1.0f)

/* CAN2 GM6020 Pitch motor (feedback ID 0x206 -> GM6020 ID 2, command frame 0x1FF slot 2) */
#define VISION_PITCH_MOTOR_CAN_ID           2U
#define VISION_PITCH_FEEDBACK_ID            0x206U
#define VISION_PITCH_TIMEOUT_MS             50U

/* Pitch encoder calibration:
   VISION_PITCH_LEVEL_ENC : raw 0..8191 reading when camera points level (0 rad).
   VISION_PITCH_ENC_SIGN  : +1.0f if tilting camera DOWN increases encoder count,
                            -1.0f if tilting camera DOWN decreases encoder count.
   VISION_PITCH_MOTOR_SIGN: +1.0f if positive GM6020 voltage increases encoder count,
                            -1.0f if positive GM6020 voltage decreases encoder count. */
#define VISION_PITCH_LEVEL_ENC              3304U
#define VISION_PITCH_ENC_SIGN               (1.0f)
#define VISION_PITCH_MOTOR_SIGN             (1.0f)

/* Pitch hard/soft mechanical limits in world REP 103 radians (down positive, up negative) */
#define VISION_PITCH_MIN_RAD                (-0.61f) /* ~-35 deg (upward limit)   */
#define VISION_PITCH_MAX_RAD                (0.44f)  /* ~+25 deg (downward limit) */

/* Pitch position PID (error in encoder counts; Ki + gravity FF compensate gravity torque) */
#define VISION_PITCH_KP                     28.0f
#define VISION_PITCH_KI                     30.0f
#define VISION_PITCH_KD                     0.15f
#define VISION_PITCH_OUT_LIMIT              10000.0f /* ~8 V cap (max 30000) */
#define VISION_PITCH_I_LIMIT                4000.0f
#define VISION_PITCH_SLEW_PER_S             25000.0f /* fast enough to overcome gravity promptly */
#define VISION_PITCH_DEADBAND_COUNTS        10.0f

/* Gravity feedforward at horizontal (world_pitch = 0), in GM6020 voltage units.
   Negative lifts the camera (toward negative REP 103 pitch). Scaled by cos(world_pitch). */
#define VISION_PITCH_GRAVITY_FF             (-2500.0f)

/* Big Yaw (CAN1 DM-J8006-2EC, MIT mode) tracking limits.
   VISION_YAW_RAW_PER_LEFT_SIGN: sign of raw encoder change when turning LEFT (+yaw).
   From CHASSIS.md: raw increases when heading decreases -> CHASSIS_YAW_SIGN = -1. */
#define VISION_YAW_RAW_PER_LEFT_SIGN        (-1.0f)
#define VISION_YAW_MAX_SPEED_RAD_S          2.5f
#define VISION_YAW_TRAVEL_RAD               2.094395f /* +/-120 deg from chassis-forward encoder index. */
#define VISION_YAW_LEAD_RAD                 0.25f

#endif /* VISION_CONFIG_H */
