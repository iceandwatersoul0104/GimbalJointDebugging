#include "vision_link.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "main.h"
#include "usbd_cdc_if.h"
#include "vision_config.h"

#define VISION_RX_BUF_SIZE     128U
#define VISION_TX_FRAME_SIZE   (RM_PROTO_HEADER_SIZE + sizeof(rm_gimbal_state_euler_payload_t) + RM_PROTO_CRC_SIZE)
#define VISION_NAV_TX_FRAME_SIZE (RM_PROTO_HEADER_SIZE + sizeof(rm_chassis_state_payload_t) + RM_PROTO_CRC_SIZE)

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
    rm_chassis_nav_command_payload_t latest_nav;
    uint32_t nav_last_rx_ms;
    uint32_t nav_valid_cnt;
    uint32_t nav_fault_cnt;
    bool     have_nav;
} s_rx;

/* Static DMA-safe TX buffers (remain valid until USB IN transfer completes). */
static uint8_t s_tx_buf[VISION_TX_FRAME_SIZE];
static uint8_t s_nav_tx_buf[VISION_NAV_TX_FRAME_SIZE];
static uint8_t s_tx_seq;
static uint8_t s_nav_tx_seq;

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

    crc = rm_crc16_ccitt_false(test_vec, sizeof(test_vec));
    dbg_vision.crc_self_test_ok = (crc == 0x29B1U) ? 1U : 0U;
}

void VisionLink_InvalidateCommand(void)
{
    s_rx.have_cmd = false;
    s_rx.have_nav = false;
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
                s_rx.latest_nav = nav;
                s_rx.nav_last_rx_ms = now_ms;
                s_rx.have_nav = true;
                s_rx.nav_valid_cnt++;
                dbg_vision.nav_rx_valid_cnt = s_rx.nav_valid_cnt;
            }
            else
            {
                s_rx.have_nav = false;
                ++s_rx.nav_fault_cnt;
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

    online = have_nav && (now_ms - last_rx_ms < RADAR_NAV_RX_TIMEOUT_MS);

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

uint8_t VisionLink_SendChassisState(const rm_chassis_state_payload_t *state)
{
    rm_chassis_state_payload_t clean;
    size_t len;
    uint8_t status;

    if (state == NULL)
    {
        return 0U;
    }

    clean = *state;
    if (!isfinite(clean.vx_mps))             { clean.vx_mps = 0.0f; }
    if (!isfinite(clean.vy_mps))             { clean.vy_mps = 0.0f; }
    if (!isfinite(clean.wz_rads))            { clean.wz_rads = 0.0f; }
    if (!isfinite(clean.odom_x_m))           { clean.odom_x_m = 0.0f; }
    if (!isfinite(clean.odom_y_m))           { clean.odom_y_m = 0.0f; }
    if (!isfinite(clean.chassis_yaw_rad))    { clean.chassis_yaw_rad = 0.0f; }
    if (!isfinite(clean.gimbal_rel_yaw_rad)) { clean.gimbal_rel_yaw_rad = 0.0f; }

    len = rm_pack_frame(s_nav_tx_buf, sizeof(s_nav_tx_buf),
                        RM_PROTO_CMD_CHASSIS_STATE, s_nav_tx_seq++,
                        &clean, (uint8_t)sizeof(clean));
    if (len == 0U)
    {
        dbg_vision.tx_fail_cnt++;
        return 0U;
    }

    status = CDC_Transmit_HS(s_nav_tx_buf, (uint16_t)len);
    if (status == USBD_OK)
    {
        dbg_vision.nav_tx_ok_cnt++;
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
