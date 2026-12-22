#include "vision_link.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "main.h"
#include "usbd_cdc_if.h"
#include "vision_config.h"

#define VISION_RX_BUF_SIZE       128U
#define VISION_TX_FRAME_SIZE     (RM_PROTO_HEADER_SIZE + sizeof(rm_gimbal_state_euler_payload_t) + RM_PROTO_CRC_SIZE)
#define VISION_NAV_TX_FRAME_SIZE (RM_PROTO_HEADER_SIZE + sizeof(rm_chassis_state_payload_t) + RM_PROTO_CRC_SIZE)
#define VISION_SPIN_TX_FRAME_SIZE (RM_PROTO_HEADER_SIZE + sizeof(rm_spin_state_t) + RM_PROTO_CRC_SIZE)
#define VISION_COMBO_TX_BUF_SIZE (VISION_SPIN_TX_FRAME_SIZE + VISION_NAV_TX_FRAME_SIZE)

#if VISION_RX_BUF_SIZE < RM_PROTO_HEADER_SIZE + RM_PROTO_MAX_PAYLOAD + RM_PROTO_CRC_SIZE
#error Vision RX buffer must hold one complete frame
#endif

volatile VisionDebug_t dbg_vision;

static struct
{
    uint8_t buf[VISION_RX_BUF_SIZE];
    size_t  size;
    rm_gimbal_command_payload_t latest_cmd;
    uint32_t last_rx_ms;
    uint32_t valid_cnt;
    uint32_t crc_err_cnt;
    uint32_t idle_cnt;
    uint32_t fault_cnt;
    bool     have_cmd;
    /* V1 0x02 nav command */
    rm_chassis_nav_command_payload_t latest_nav;
    uint32_t nav_last_rx_ms;
    uint32_t nav_valid_cnt;
    uint32_t nav_fault_cnt;
    bool     have_nav;
    bool     seen_v1;
    /* V2 0x03 spin nav command */
    rm_spin_nav_cmd_t latest_spin;
    uint8_t  spin_last_seq;
    uint8_t  spin_eff_ttl_ms;
    bool     spin_have_seq;
    bool     spin_have_cmd;
    bool     spin_is_stop;
    bool     spin_cmd_rejected;
    bool     proto_conflict;
    bool     seen_v2;
    uint32_t spin_last_rx_ms;
    uint32_t spin_last_motion_ms;
    uint32_t spin_valid_cnt;
    uint32_t spin_stop_cnt;
    uint32_t spin_motion_cnt;
} s_rx;

/* Static DMA-safe TX buffers (remain valid until USB IN transfer completes). */
static uint8_t s_tx_buf[VISION_TX_FRAME_SIZE];
static uint8_t s_combo_tx_buf[VISION_COMBO_TX_BUF_SIZE];
static uint8_t s_tx_seq;
static uint8_t s_nav_tx_seq;
static uint8_t s_spin_tx_seq;
static uint32_t s_last_chassis_tx_ms;
static uint32_t s_last_spin_tx_us;
static bool s_have_chassis_tx_ms;
static bool s_have_spin_tx_us;

void VisionLink_Init(void)
{
    static const uint8_t test_vec[9] = {
        0x31U, 0x32U, 0x33U, 0x34U, 0x35U, 0x36U, 0x37U, 0x38U, 0x39U
    };
    uint16_t crc;

    memset(&s_rx, 0, sizeof(s_rx));
    memset((void *)&dbg_vision, 0, sizeof(dbg_vision));
    s_tx_seq = 0U;
    s_nav_tx_seq = 0U;
    s_spin_tx_seq = 0U;
    s_last_chassis_tx_ms = 0U;
    s_last_spin_tx_us = 0U;
    s_have_chassis_tx_ms = false;
    s_have_spin_tx_us = false;

    crc = rm_crc16_ccitt_false(test_vec, sizeof(test_vec));
    dbg_vision.crc_self_test_ok = (crc == 0x29B1U) ? 1U : 0U;
}

void VisionLink_InvalidateCommand(void)
{
    s_rx.have_cmd = false;
    s_rx.have_nav = false;
    s_rx.spin_have_cmd = false;
    s_rx.spin_is_stop = true;
    s_rx.size = 0U;
    ++s_rx.fault_cnt;
    ++s_rx.nav_fault_cnt;
}

static void parse_rx(uint32_t now_ms)
{
    size_t offset = 0U;

    while (offset < s_rx.size)
    {
        uint8_t cmd_id;
        uint8_t payload_len;
        size_t frame_len;
        uint16_t expect_crc;
        uint16_t actual_crc;

        if (s_rx.buf[offset] != RM_PROTO_SOF)
        {
            ++offset;
            continue;
        }
        if (s_rx.size - offset < RM_PROTO_HEADER_SIZE)
        {
            break; /* Wait for complete header. */
        }

        cmd_id      = s_rx.buf[offset + 1U];
        payload_len = s_rx.buf[offset + 2U];
        if (payload_len > RM_PROTO_MAX_PAYLOAD)
        {
            ++offset; /* Invalid length -> false SOF, resync by 1 byte. */
            continue;
        }

        frame_len = RM_PROTO_HEADER_SIZE + (size_t)payload_len + RM_PROTO_CRC_SIZE;
        if (s_rx.size - offset < frame_len)
        {
            break; /* Half frame, wait for remaining bytes. */
        }

        expect_crc = rm_crc16_ccitt_false(s_rx.buf + offset,
                                          RM_PROTO_HEADER_SIZE + (size_t)payload_len);
        actual_crc = (uint16_t)s_rx.buf[offset + RM_PROTO_HEADER_SIZE + payload_len] |
                     (uint16_t)((uint16_t)s_rx.buf[offset + RM_PROTO_HEADER_SIZE + payload_len + 1U] << 8U);
        if (actual_crc != expect_crc)
        {
            s_rx.crc_err_cnt++;
            dbg_vision.rx_crc_err_cnt = s_rx.crc_err_cnt;
            ++offset; /* Resync by 1 byte on CRC failure. */
            continue;
        }

        if (cmd_id == RM_PROTO_CMD_GIMBAL_COMMAND &&
            payload_len == sizeof(rm_gimbal_command_payload_t))
        {
            rm_gimbal_command_payload_t cmd;
            memcpy(&cmd, s_rx.buf + offset + RM_PROTO_HEADER_SIZE, sizeof(cmd));
            if (cmd.tracking <= 1U && isfinite(cmd.distance) &&
                fabsf(cmd.yaw) <= VISION_RX_YAW_MAX_ABS_RAD &&
                fabsf(cmd.pitch) <= VISION_RX_PITCH_MAX_ABS_RAD)
            {
                if (s_rx.have_cmd && now_ms - s_rx.last_rx_ms >= VISION_RX_TIMEOUT_MS)
                {
                    ++s_rx.fault_cnt;
                }
                if (cmd.tracking == 0U)
                {
                    ++s_rx.idle_cnt;
                }
                s_rx.latest_cmd = cmd;
                s_rx.last_rx_ms = now_ms;
                s_rx.have_cmd = true;
                s_rx.valid_cnt++;
                dbg_vision.rx_valid_cnt = s_rx.valid_cnt;
            }
            else
            {
                s_rx.have_cmd = false;
                ++s_rx.fault_cnt;
            }
        }
        else if (cmd_id == RM_PROTO_CMD_CHASSIS_NAV &&
                 payload_len == sizeof(rm_chassis_nav_command_payload_t))
        {
            rm_chassis_nav_command_payload_t nav;
            memcpy(&nav, s_rx.buf + offset + RM_PROTO_HEADER_SIZE, sizeof(nav));
            if (isfinite(nav.vx_mps) && isfinite(nav.vy_mps) && isfinite(nav.wz_rads) &&
                fabsf(nav.vx_mps) <= RADAR_NAV_RX_MAX_VEL_MPS &&
                fabsf(nav.vy_mps) <= RADAR_NAV_RX_MAX_VEL_MPS &&
                fabsf(nav.wz_rads) <= RADAR_NAV_RX_MAX_OMEGA_RADS)
            {
                if (s_rx.seen_v2 && (now_ms - s_rx.spin_last_rx_ms) < RADAR_PROTO_CONFLICT_WINDOW_MS)
                {
                    /* V1 (0x02) vs V2 (0x03) session conflict: immediately stop & latch 0x0100. */
                    s_rx.proto_conflict = true;
                    s_rx.have_nav = false;
                    s_rx.spin_have_cmd = false;
                    s_rx.spin_is_stop = true;
                }
                else
                {
                    s_rx.latest_nav = nav;
                    s_rx.have_nav = true;
                }
                s_rx.nav_last_rx_ms = now_ms;
                s_rx.seen_v1 = true;
                s_rx.nav_valid_cnt++;
                dbg_vision.nav_rx_valid_cnt = s_rx.nav_valid_cnt;
            }
            else
            {
                s_rx.have_nav = false;
                ++s_rx.nav_fault_cnt;
            }
        }
        else if (cmd_id == RM_PROTO_CMD_SPIN_NAV &&
                 payload_len == sizeof(rm_spin_nav_cmd_t))
        {
            const uint8_t frame_seq = s_rx.buf[offset + 3U];
            rm_spin_nav_cmd_t spin;
            bool valid_fields;
            bool is_stop;
            bool tracking_enabled;
            bool spin_flag_contradiction;
            bool seq_ok;

            memcpy(&spin, s_rx.buf + offset + RM_PROTO_HEADER_SIZE, sizeof(spin));
            tracking_enabled = (spin.mode == RM_SPIN_MODE_TRACKING) &&
                               ((spin.flags & RM_SPIN_CMD_ENABLE) != 0U);
            spin_flag_contradiction = ((spin.flags & RM_SPIN_CMD_CHASSIS_SPIN_REQ) == 0U) &&
                                      (fabsf(spin.chassis_rate_rads) > 0.05f);
            valid_fields = (spin.version == RM_SPIN_PROTO_VERSION) &&
                           (spin.mode <= RM_SPIN_MODE_TRACKING) &&
                           ((spin.flags & (uint8_t)(~RM_SPIN_CMD_FLAGS_KNOWN_MASK)) == 0U) &&
                           isfinite(spin.vx_gimbal_mps) && isfinite(spin.vy_gimbal_mps) &&
                           isfinite(spin.chassis_rate_rads) && isfinite(spin.patrol_rate_rads) &&
                           (fabsf(spin.vx_gimbal_mps) <= RADAR_NAV_RX_MAX_VEL_MPS) &&
                           (fabsf(spin.vy_gimbal_mps) <= RADAR_NAV_RX_MAX_VEL_MPS) &&
                           (fabsf(spin.chassis_rate_rads) <= RADAR_NAV_RX_MAX_OMEGA_RADS) &&
                           (fabsf(spin.patrol_rate_rads) <= RADAR_NAV_RX_MAX_OMEGA_RADS) &&
                           !tracking_enabled && !spin_flag_contradiction;

            if (!valid_fields)
            {
                /* Reject illegal frame: revoke motion, latch 0x0020, do NOT update echo_seq or watchdog. */
                s_rx.spin_cmd_rejected = true;
                s_rx.spin_have_cmd = false;
                s_rx.spin_is_stop = true;
                ++s_rx.nav_fault_cnt;
            }
            else
            {
                is_stop = ((spin.flags & RM_SPIN_CMD_ENABLE) == 0U) ||
                          (spin.mode == RM_SPIN_MODE_STOP) ||
                          (spin.ttl_ms == 0U);

                /* Check V1/V2 conflict within 500 ms window */
                if (s_rx.seen_v1 && (now_ms - s_rx.nav_last_rx_ms) < RADAR_PROTO_CONFLICT_WINDOW_MS)
                {
                    s_rx.proto_conflict = true;
                    s_rx.have_nav = false;
                    s_rx.spin_have_cmd = false;
                    s_rx.spin_is_stop = true;
                    s_rx.seen_v2 = true;
                    s_rx.spin_last_rx_ms = now_ms;
                }
                else
                {
                    if (!s_rx.spin_have_seq)
                    {
                        seq_ok = true;
                    }
                    else
                    {
                        const uint8_t d = (uint8_t)(frame_seq - s_rx.spin_last_seq);
                        if (d >= 1U && d <= 127U)
                        {
                            seq_ok = true;
                        }
                        else if (is_stop &&
                                 ((now_ms - s_rx.spin_last_rx_ms) >= RADAR_NAV_RX_TIMEOUT_MS ||
                                  (s_rx.spin_is_stop && frame_seq == 0U)))
                        {
                            /* Reconnect / host restart: legal STOP rebuilds seq baseline. */
                            seq_ok = true;
                        }
                        else
                        {
                            seq_ok = false;
                        }
                    }

                    if (seq_ok)
                    {
                        s_rx.spin_have_seq = true;
                        s_rx.spin_last_seq = frame_seq;
                        s_rx.spin_last_rx_ms = now_ms;
                        s_rx.seen_v2 = true;
                        s_rx.spin_valid_cnt++;
                        dbg_vision.spin_rx_valid_cnt = s_rx.spin_valid_cnt;

                        if (is_stop)
                        {
                            /* Legal STOP: revoke motion, clear comm faults, advance handshake stop counter. */
                            memset(&s_rx.latest_spin, 0, sizeof(s_rx.latest_spin));
                            s_rx.latest_spin.version = RM_SPIN_PROTO_VERSION;
                            s_rx.latest_spin.mode = RM_SPIN_MODE_STOP;
                            s_rx.spin_eff_ttl_ms = 0U;
                            s_rx.spin_is_stop = true;
                            s_rx.spin_have_cmd = false;
                            s_rx.spin_cmd_rejected = false;
                            s_rx.proto_conflict = false;
                            s_rx.spin_stop_cnt++;
                        }
                        else
                        {
                            s_rx.latest_spin = spin;
                            s_rx.spin_eff_ttl_ms = (spin.ttl_ms > RADAR_NAV_RX_TIMEOUT_MS)
                                                       ? (uint8_t)RADAR_NAV_RX_TIMEOUT_MS
                                                       : spin.ttl_ms;
                            s_rx.spin_is_stop = false;
                            s_rx.spin_have_cmd = true;
                            s_rx.spin_last_motion_ms = now_ms;
                            s_rx.spin_motion_cnt++;
                        }
                    }
                    else if (is_stop)
                    {
                        /* Out-of-order/duplicate STOP: still stop immediately, do NOT refresh watchdog. */
                        s_rx.spin_have_cmd = false;
                        s_rx.spin_is_stop = true;
                    }
                }
            }
        }
        offset += frame_len;
    }

    if (offset > 0U)
    {
        memmove(s_rx.buf, s_rx.buf + offset, s_rx.size - offset);
        s_rx.size -= offset;
    }
}

void VisionLink_FeedRx(const uint8_t *data, uint32_t len, uint32_t now_ms)
{
    if (data == NULL)
    {
        return;
    }

    dbg_vision.rx_bytes += len;
    while (len != 0U)
    {
        const size_t available = sizeof(s_rx.buf) - s_rx.size;
        const size_t count = len < available ? len : available;

        /* Parse before copying the next chunk so early stop frames survive USB bursts. */
        memcpy(s_rx.buf + s_rx.size, data, count);
        s_rx.size += count;
        parse_rx(now_ms);
        data += count;
        len -= (uint32_t)count;
    }
}

void VisionLink_GetCommand(VisionCommand_t *out)
{
    rm_gimbal_command_payload_t cmd;
    uint32_t last_rx_ms;
    uint32_t now_ms;
    uint32_t valid_cnt;
    uint32_t crc_err_cnt;
    uint32_t primask;
    bool have_cmd;
    bool online;

    if (out == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    cmd         = s_rx.latest_cmd;
    last_rx_ms  = s_rx.last_rx_ms;
    valid_cnt   = s_rx.valid_cnt;
    crc_err_cnt = s_rx.crc_err_cnt;
    out->idle_cnt = s_rx.idle_cnt;
    out->fault_cnt = s_rx.fault_cnt;
    have_cmd    = s_rx.have_cmd;
    now_ms      = HAL_GetTick();
    __set_PRIMASK(primask);

    online = have_cmd && now_ms - last_rx_ms < VISION_RX_TIMEOUT_MS;

    out->yaw         = cmd.yaw;
    out->pitch       = cmd.pitch;
    out->distance    = cmd.distance;
    out->last_rx_ms  = last_rx_ms;
    out->valid_cnt   = valid_cnt;
    out->crc_err_cnt = crc_err_cnt;
    out->online      = online;
    out->tracking    = (online && cmd.tracking != 0U) ? 1U : 0U;
    out->fire        = 0U;
}

void VisionLink_GetRadarNavCommand(RadarNavCommand_t *out)
{
    rm_chassis_nav_command_payload_t nav;
    uint32_t last_rx_ms;
    uint32_t now_ms;
    uint32_t valid_cnt;
    uint32_t fault_cnt;
    uint32_t primask;
    bool have_nav;
    bool online;

    if (out == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    nav        = s_rx.latest_nav;
    last_rx_ms = s_rx.nav_last_rx_ms;
    valid_cnt  = s_rx.nav_valid_cnt;
    fault_cnt  = s_rx.nav_fault_cnt;
    have_nav   = s_rx.have_nav;
    now_ms     = HAL_GetTick();
    __set_PRIMASK(primask);

    online = have_nav && !s_rx.proto_conflict &&
             !(s_rx.seen_v2 && (now_ms - s_rx.spin_last_rx_ms) < RADAR_PROTO_CONFLICT_WINDOW_MS) &&
             (now_ms - last_rx_ms < RADAR_NAV_RX_TIMEOUT_MS);

    out->vx_mps        = online ? nav.vx_mps : 0.0f;
    out->vy_mps        = online ? nav.vy_mps : 0.0f;
    out->wz_rads       = online ? nav.wz_rads : 0.0f;
    out->enable        = (online && (nav.flags & RM_NAV_FLAG_ENABLE) != 0U) ? 1U : 0U;
    out->spintop       = (online && (nav.flags & RM_NAV_FLAG_SPINTOP) != 0U) ? 1U : 0U;
    out->frame_chassis = (online && (nav.flags & RM_NAV_FLAG_FRAME_CHASSIS) != 0U) ? 1U : 0U;
    out->online        = online ? 1U : 0U;
    out->last_rx_ms    = last_rx_ms;
    out->valid_cnt     = valid_cnt;
    out->fault_cnt     = fault_cnt;
}

void VisionLink_GetSpinNavCommand(SpinNavCommand_t *out)
{
    rm_spin_nav_cmd_t spin;
    uint32_t last_rx_ms;
    uint32_t last_motion_ms;
    uint32_t now_ms;
    uint32_t valid_cnt;
    uint32_t stop_cnt;
    uint32_t motion_cnt;
    uint8_t echo_seq;
    uint8_t eff_ttl_ms;
    bool have_seq;
    bool have_cmd;
    bool is_stop;
    bool cmd_rejected;
    bool proto_conflict;
    bool motion_fresh;
    bool link_online;
    uint32_t primask;

    if (out == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    spin           = s_rx.latest_spin;
    last_rx_ms     = s_rx.spin_last_rx_ms;
    last_motion_ms = s_rx.spin_last_motion_ms;
    valid_cnt      = s_rx.spin_valid_cnt;
    stop_cnt       = s_rx.spin_stop_cnt;
    motion_cnt     = s_rx.spin_motion_cnt;
    echo_seq       = s_rx.spin_last_seq;
    eff_ttl_ms     = s_rx.spin_eff_ttl_ms;
    have_seq       = s_rx.spin_have_seq;
    have_cmd       = s_rx.spin_have_cmd;
    is_stop        = s_rx.spin_is_stop;
    cmd_rejected   = s_rx.spin_cmd_rejected;
    proto_conflict = s_rx.proto_conflict;
    now_ms         = HAL_GetTick();
    __set_PRIMASK(primask);

    link_online = have_seq && ((now_ms - last_rx_ms) < RADAR_NAV_RX_TIMEOUT_MS);
    motion_fresh = have_cmd && !is_stop && !cmd_rejected && !proto_conflict &&
                   (eff_ttl_ms > 0U) && ((now_ms - last_motion_ms) < (uint32_t)eff_ttl_ms);

    out->vx_gimbal_mps     = motion_fresh ? spin.vx_gimbal_mps : 0.0f;
    out->vy_gimbal_mps     = motion_fresh ? spin.vy_gimbal_mps : 0.0f;
    out->chassis_rate_rads = motion_fresh ? spin.chassis_rate_rads : 0.0f;
    out->patrol_rate_rads  = motion_fresh ? spin.patrol_rate_rads : 0.0f;
    out->flags             = motion_fresh ? spin.flags : 0U;
    out->mode              = motion_fresh ? spin.mode : RM_SPIN_MODE_STOP;
    out->ttl_ms            = eff_ttl_ms;
    out->echo_seq          = have_seq ? echo_seq : 0U;
    out->have_seq          = have_seq ? 1U : 0U;
    out->is_stop           = is_stop ? 1U : 0U;
    out->motion_fresh      = motion_fresh ? 1U : 0U;
    out->link_online       = link_online ? 1U : 0U;
    out->cmd_rejected      = cmd_rejected ? 1U : 0U;
    out->proto_conflict    = proto_conflict ? 1U : 0U;
    out->last_rx_ms        = last_rx_ms;
    out->valid_cnt         = valid_cnt;
    out->stop_cnt          = stop_cnt;
    out->motion_cnt        = motion_cnt;
}

uint8_t VisionLink_SendState(float yaw_rad, float pitch_rad, float roll_rad, uint32_t now_ms)
{
    rm_gimbal_state_euler_payload_t payload;
    size_t len;
    uint8_t status;

    if (!isfinite(yaw_rad))   { yaw_rad = 0.0f; }
    if (!isfinite(pitch_rad)) { pitch_rad = 0.0f; }
    if (!isfinite(roll_rad))  { roll_rad = 0.0f; }

    payload.mcu_time_ms  = now_ms;
    payload.yaw          = yaw_rad;
    payload.pitch        = pitch_rad;
    payload.roll         = roll_rad;
    payload.bullet_speed = VISION_BULLET_SPEED_MPS;
    payload.enemy_color  = VISION_ENEMY_COLOR;
    payload.mode         = VISION_MODE_ID;
    payload.fire_allowed = VISION_FIRE_ALLOWED;

    len = rm_pack_frame(s_tx_buf, sizeof(s_tx_buf),
                        RM_PROTO_CMD_GIMBAL_STATE_EULER, s_tx_seq++,
                        &payload, (uint8_t)sizeof(payload));
    if (len == 0U)
    {
        dbg_vision.tx_fail_cnt++;
        return 0U;
    }

    status = CDC_Transmit_HS(s_tx_buf, (uint16_t)len);
    if (status == USBD_OK)
    {
        dbg_vision.tx_ok_cnt++;
        return 1U;
    }
    if (status == USBD_BUSY)
    {
        dbg_vision.tx_busy_cnt++;
    }
    else
    {
        dbg_vision.tx_fail_cnt++;
    }
    return 0U;
}

static void sanitize_chassis_state(rm_chassis_state_payload_t *clean)
{
    if (!isfinite(clean->vx_mps))             { clean->vx_mps = 0.0f; }
    if (!isfinite(clean->vy_mps))             { clean->vy_mps = 0.0f; }
    if (!isfinite(clean->wz_rads))            { clean->wz_rads = 0.0f; }
    if (!isfinite(clean->odom_x_m))           { clean->odom_x_m = 0.0f; }
    if (!isfinite(clean->odom_y_m))           { clean->odom_y_m = 0.0f; }
    if (!isfinite(clean->chassis_yaw_rad))    { clean->chassis_yaw_rad = 0.0f; }
    if (!isfinite(clean->gimbal_rel_yaw_rad)) { clean->gimbal_rel_yaw_rad = 0.0f; }
}

static void sanitize_spin_state(rm_spin_state_t *clean)
{
    if (!isfinite(clean->theta_rel_rad))  { clean->theta_rel_rad = 0.0f; }
    if (!isfinite(clean->omega_rel_rads)) { clean->omega_rel_rads = 0.0f; }
    if (!isfinite(clean->gimbal_w_rads))  { clean->gimbal_w_rads = 0.0f; }
    if (!isfinite(clean->chassis_w_rads)) { clean->chassis_w_rads = 0.0f; }
}

uint8_t VisionLink_SendSpinAndChassis(const rm_spin_state_t *spin,
                                      const rm_chassis_state_payload_t *chassis)
{
    size_t total_len = 0U;
    bool send_spin = false;
    bool send_chassis = false;
    uint32_t spin_us = 0U;
    uint32_t chassis_ms = 0U;
    uint8_t status;

    if (spin != NULL)
    {
        if (!s_have_spin_tx_us || (int32_t)(spin->mcu_time_us - s_last_spin_tx_us) > 0)
        {
            rm_spin_state_t clean_s = *spin;
            size_t n;
            sanitize_spin_state(&clean_s);
            n = rm_pack_frame(s_combo_tx_buf + total_len, sizeof(s_combo_tx_buf) - total_len,
                              RM_PROTO_CMD_SPIN_STATE, s_spin_tx_seq,
                              &clean_s, (uint8_t)sizeof(clean_s));
            if (n > 0U)
            {
                total_len += n;
                send_spin = true;
                spin_us = clean_s.mcu_time_us;
            }
        }
    }

    if (chassis != NULL)
    {
        if (!s_have_chassis_tx_ms || (int32_t)(chassis->mcu_time_ms - s_last_chassis_tx_ms) > 0)
        {
            rm_chassis_state_payload_t clean_c = *chassis;
            size_t n;
            sanitize_chassis_state(&clean_c);
            n = rm_pack_frame(s_combo_tx_buf + total_len, sizeof(s_combo_tx_buf) - total_len,
                              RM_PROTO_CMD_CHASSIS_STATE, s_nav_tx_seq,
                              &clean_c, (uint8_t)sizeof(clean_c));
            if (n > 0U)
            {
                total_len += n;
                send_chassis = true;
                chassis_ms = clean_c.mcu_time_ms;
            }
        }
    }

    if (total_len == 0U)
    {
        return 0U;
    }

    status = CDC_Transmit_HS(s_combo_tx_buf, (uint16_t)total_len);
    if (status == USBD_OK)
    {
        if (send_spin)
        {
            s_spin_tx_seq++;
            s_last_spin_tx_us = spin_us;
            s_have_spin_tx_us = true;
            dbg_vision.spin_tx_ok_cnt++;
        }
        if (send_chassis)
        {
            s_nav_tx_seq++;
            s_last_chassis_tx_ms = chassis_ms;
            s_have_chassis_tx_ms = true;
            dbg_vision.nav_tx_ok_cnt++;
        }
        return 1U;
    }
    if (status == USBD_BUSY)
    {
        dbg_vision.tx_busy_cnt++;
    }
    else
    {
        dbg_vision.tx_fail_cnt++;
    }
    return 0U;
}

uint8_t VisionLink_SendChassisState(const rm_chassis_state_payload_t *state)
{
    return VisionLink_SendSpinAndChassis(NULL, state);
}

uint8_t VisionLink_SendSpinState(const rm_spin_state_t *state)
{
    return VisionLink_SendSpinAndChassis(state, NULL);
}
