#include "debug_link.h"

#include <string.h>
#include "crc16.h"
#include "main.h"

#define UART7_ERRORS (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)
#define RX_MAX_BYTES 112U
#define LEGACY_TUNE_BYTES 60U

static uint8_t s_tx_buf[sizeof(DebugWireFrameV4_t)];
static volatile uint16_t s_tx_len;
static volatile uint16_t s_tx_pos;
static volatile uint8_t s_tx_busy;
static uint32_t s_tx_started_ms;
static uint8_t s_ready;

static uint32_t s_sequence;
static volatile uint32_t s_dropped_frames;
static uint32_t s_last_publish_ms;

static uint8_t s_rx_buf[RX_MAX_BYTES];
static uint8_t s_rx_used;
static volatile uint16_t s_report_rate_hz = DEBUG_LINK_DEFAULT_RATE_HZ;
static volatile uint16_t s_rx_cmd_count;
static volatile uint16_t s_last_rx_seq;
static volatile uint16_t s_rx_crc_errors;
static volatile uint8_t s_pending_actions;
static DebugTuneParams_t s_rx_tune;
static DebugManeuverCmd_t s_rx_maneuver;
volatile DebugSwdMailbox_t g_dbg_mailbox = {
    .magic = DEBUG_SWD_MAILBOX_MAGIC,
    .req_seq = 0U,
    .ack_seq = 0U,
    .cmd_id = 0U,
};

static float clamp_finite(float v, float lo, float hi, float fallback)
{
    if (!(v >= -1.0e6f && v <= 1.0e6f))
    {
        return fallback;
    }
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

static void sanitize_tune_params(DebugTuneParams_t *p, uint8_t has_mit_ext)
{
    p->wheel_kp = clamp_finite(p->wheel_kp, 0.0f, 18.0f, 2.2f);
    p->wheel_ki = clamp_finite(p->wheel_ki, 0.0f, 50.0f, 26.0f);
    p->wheel_kd = clamp_finite(p->wheel_kd, 0.0f, 0.50f, 0.035f);
    p->wheel_ff_current = clamp_finite(p->wheel_ff_current, 0.0f, 1800.0f, 650.0f);
    p->wheel_max_current = clamp_finite(p->wheel_max_current, 2000.0f, 12000.0f, 8000.0f);
    p->imu_yaw_kp = clamp_finite(p->imu_yaw_kp, 1.0f, 8.5f, 4.6f);
    p->imu_yaw_ki = clamp_finite(p->imu_yaw_ki, 0.0f, 6.0f, 1.0f);
    p->imu_yaw_kd = clamp_finite(p->imu_yaw_kd, 0.0f, 0.50f, 0.06f);
    p->lqr_yaw_kp = clamp_finite(p->lqr_yaw_kp, 0.0f, 4500.0f, 1950.0f);
    p->lqr_omega_kd = clamp_finite(p->lqr_omega_kd, 0.0f, 1200.0f, 225.0f);
    p->spintop_lead_s = clamp_finite(p->spintop_lead_s, -0.15f, 0.20f, 0.0185f);
    p->max_wheel_rpm = clamp_finite(p->max_wheel_rpm, 1500.0f, 6800.0f, 5200.0f);
    p->max_translate_rpm = clamp_finite(p->max_translate_rpm, 600.0f, 4500.0f, 2700.0f);
    p->spintop_base_rpm = clamp_finite(p->spintop_base_rpm, 600.0f, 4200.0f, 2750.0f);
    p->spintop_target_rads = clamp_finite(p->spintop_target_rads, 1.0f, 14.0f, 7.0f);
    if (has_mit_ext != 0U)
    {
        p->wheel_mit_kp = clamp_finite(p->wheel_mit_kp, 0.0f, 600.0f, 380.0f);
        p->wheel_mit_kd = clamp_finite(p->wheel_mit_kd, 0.0f, 110.0f, 56.4f);
        /* Force yaw_mit_kp = 0 (100Hz CAN pos_raw staircase would excite 20kHz FOC buzz)
           and cap yaw_mit_kd <= 3.5 for silent J8006 operation. */
        p->yaw_mit_kp = 0.0f;
        p->yaw_mit_kd = clamp_finite(p->yaw_mit_kd, 1.2f, 3.5f, 3.35f);
    }
    else
    {
        p->wheel_mit_kp = 0.0f;
        p->wheel_mit_kd = 0.0f;
        p->yaw_mit_kp = 0.0f;
        p->yaw_mit_kd = 3.5f;
    }
}

static void sanitize_maneuver_cmd(DebugManeuverCmd_t *m)
{
    if (m->leg_ms < 100U)
    {
        m->leg_ms = 100U;
    }
    else if (m->leg_ms > 2000U)
    {
        m->leg_ms = 2000U;
    }
    m->vx_norm = clamp_finite(m->vx_norm, -1.0f, 1.0f, 0.0f);
    m->vy_norm = clamp_finite(m->vy_norm, -1.0f, 1.0f, 0.0f);
    m->wz_norm = clamp_finite(m->wz_norm, -1.0f, 1.0f, 0.0f);
    m->fence_m = clamp_finite(m->fence_m, 0.20f, 1.50f, 0.90f);
}

static void rx_resync_one(void)
{
    uint8_t i;
    for (i = 1U; i < s_rx_used; ++i)
    {
        if (s_rx_buf[i] == 0xA5U && (i + 1U == s_rx_used || s_rx_buf[i + 1U] == 0x5AU))
        {
            s_rx_used = (uint8_t)(s_rx_used - i);
            memmove(s_rx_buf, &s_rx_buf[i], s_rx_used);
            return;
        }
    }
    s_rx_used = 0U;
}

static void handle_fixed_cmd_v81(void)
{
    const uint16_t expected_crc = (uint16_t)s_rx_buf[10] | ((uint16_t)s_rx_buf[11] << 8U);
    const uint16_t actual_crc = Crc16_Mcrf4xx(s_rx_buf, sizeof(DebugWireCmd_t) - 2U);

    if (actual_crc != expected_crc)
    {
        ++s_rx_crc_errors;
        rx_resync_one();
        return;
    }

    {
        DebugWireCmd_t cmd;
        memcpy(&cmd, s_rx_buf, sizeof(cmd));
        s_rx_used = 0U;
        s_last_rx_seq = cmd.seq;
        ++s_rx_cmd_count;

        switch (cmd.cmd_id)
        {
        case DEBUG_CMD_PING:
            break;
        case DEBUG_CMD_SET_RATE_HZ:
            if (cmd.param == 0U)
            {
                s_report_rate_hz = 0U;
            }
            else if (cmd.param < 5U)
            {
                s_report_rate_hz = 5U;
            }
            else if (cmd.param > DEBUG_LINK_MAX_RATE_HZ)
            {
                s_report_rate_hz = DEBUG_LINK_MAX_RATE_HZ;
            }
            else
            {
                s_report_rate_hz = (uint16_t)cmd.param;
            }
            break;
        case DEBUG_CMD_RESET_ODOM:
            s_pending_actions |= DEBUG_ACTION_RESET_ODOM;
            break;
        case DEBUG_CMD_RESET_STATS:
            s_dropped_frames = 0U;
            s_rx_crc_errors = 0U;
            s_pending_actions |= DEBUG_ACTION_RESET_STATS;
            break;
        default:
            break;
        }
    }
}

static void handle_payload_cmd_v82(uint16_t declared_size)
{
    const uint16_t expected_crc = (uint16_t)s_rx_buf[declared_size - 2U] |
                                  ((uint16_t)s_rx_buf[declared_size - 1U] << 8U);
    const uint16_t actual_crc = Crc16_Mcrf4xx(s_rx_buf, (size_t)(declared_size - 2U));
    DebugWirePayloadHdr_t hdr;
    const size_t payload_len = (size_t)declared_size - sizeof(DebugWirePayloadHdr_t) - 2U;
    const uint8_t *payload = &s_rx_buf[sizeof(DebugWirePayloadHdr_t)];

    if (actual_crc != expected_crc)
    {
        ++s_rx_crc_errors;
        rx_resync_one();
        return;
    }

    memcpy(&hdr, s_rx_buf, sizeof(hdr));
    s_last_rx_seq = hdr.seq;
    ++s_rx_cmd_count;

    switch (hdr.cmd_id)
    {
    case DEBUG_PCMD_STOP_ABORT:
        s_rx_maneuver.type = DEBUG_MANEUVER_STOP;
        s_pending_actions |= DEBUG_ACTION_MANEUVER_ABORT;
        break;

    case DEBUG_PCMD_RESET_DEFAULT:
        s_pending_actions |= DEBUG_ACTION_TUNE_DEFAULT;
        break;

    case DEBUG_PCMD_SET_TUNE_PARAMS:
        if (payload_len == sizeof(DebugTuneParams_t) || payload_len == LEGACY_TUNE_BYTES)
        {
            DebugTuneParams_t p;
            memset(&p, 0, sizeof(p));
            memcpy(&p, payload, payload_len);
            sanitize_tune_params(&p, payload_len == sizeof(DebugTuneParams_t) ? 1U : 0U);
            s_rx_tune = p;
            s_pending_actions |= DEBUG_ACTION_TUNE_UPDATED;
        }
        break;

    case DEBUG_PCMD_RUN_MANEUVER:
        if (payload_len == sizeof(DebugManeuverCmd_t))
        {
            DebugManeuverCmd_t m;
            memcpy(&m, payload, sizeof(m));
            if (m.type == DEBUG_MANEUVER_STOP)
            {
                s_rx_maneuver.type = DEBUG_MANEUVER_STOP;
                s_pending_actions |= DEBUG_ACTION_MANEUVER_ABORT;
            }
            else if (m.type <= DEBUG_MANEUVER_STRAFE_ROUNDTRIP)
            {
                sanitize_maneuver_cmd(&m);
                s_rx_maneuver = m;
                s_pending_actions |= (DEBUG_ACTION_RESET_ODOM | DEBUG_ACTION_MANEUVER_NEW);
            }
        }
        break;

    default:
        break;
    }

    s_rx_used = 0U;
}

static void rx_accept_byte(uint8_t byte)
{
    if (s_rx_used == 0U && byte != 0xA5U)
    {
        return;
    }
    if (s_rx_used >= RX_MAX_BYTES)
    {
        rx_resync_one();
    }

    s_rx_buf[s_rx_used++] = byte;
    while ((s_rx_used >= 2U && s_rx_buf[1] != 0x5AU) ||
           (s_rx_used >= 3U && s_rx_buf[2] != DEBUG_LINK_CMD_VERSION &&
            s_rx_buf[2] != DEBUG_LINK_PCMD_VERSION) ||
           (s_rx_used >= 6U && s_rx_buf[2] == DEBUG_LINK_PCMD_VERSION &&
            (((uint16_t)s_rx_buf[4] | ((uint16_t)s_rx_buf[5] << 8U)) < 10U ||
             ((uint16_t)s_rx_buf[4] | ((uint16_t)s_rx_buf[5] << 8U)) > RX_MAX_BYTES)))
    {
        rx_resync_one();
    }

    if (s_rx_used >= 3U && s_rx_buf[2] == DEBUG_LINK_CMD_VERSION)
    {
        if (s_rx_used == sizeof(DebugWireCmd_t))
        {
            handle_fixed_cmd_v81();
        }
    }
    else if (s_rx_used >= 6U && s_rx_buf[2] == DEBUG_LINK_PCMD_VERSION)
    {
        const uint16_t declared_size = (uint16_t)s_rx_buf[4] | ((uint16_t)s_rx_buf[5] << 8U);
        if (s_rx_used == declared_size)
        {
            handle_payload_cmd_v82(declared_size);
        }
    }
}

static void tx_fill_fifo(void)
{
    uint16_t pos = s_tx_pos;
    const uint16_t len = s_tx_len;

    while (pos < len && (UART7->ISR & USART_ISR_TXE_TXFNF) != 0U)
    {
        UART7->TDR = s_tx_buf[pos++];
    }
    s_tx_pos = pos;
    if (pos >= len)
    {
        CLEAR_BIT(UART7->CR3, USART_CR3_TXFTIE);
        SET_BIT(UART7->CR1, USART_CR1_TCIE);
    }
}

void DebugLink_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    UART_HandleTypeDef uart = {0};

    s_tx_len = 0U;
    s_tx_pos = 0U;
    s_tx_busy = 0U;
    s_tx_started_ms = 0U;
    s_ready = 0U;
    s_sequence = 0U;
    s_dropped_frames = 0U;
    s_last_publish_ms = 0U;
    s_rx_used = 0U;
    s_report_rate_hz = DEBUG_LINK_DEFAULT_RATE_HZ;
    s_rx_cmd_count = 0U;
    s_last_rx_seq = 0U;
    s_rx_crc_errors = 0U;
    s_pending_actions = 0U;
    memset(&s_rx_tune, 0, sizeof(s_rx_tune));
    memset(&s_rx_maneuver, 0, sizeof(s_rx_maneuver));

    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_UART7_CLK_ENABLE();

    /* CtrBoard-H7 V1.0 UART7 connector (PE7/PE8) wired straight-through to DAP_WL:
       enable STM32H7 hardware TX/RX pin swap (CR2.SWAP: PE7=TX -> DAP_WL RX, PE8=RX <- DAP_WL TX). */
    gpio.Pin = GPIO_PIN_7 | GPIO_PIN_8;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_UART7;
    HAL_GPIO_Init(GPIOE, &gpio);

    uart.Instance = UART7;
    uart.Init.BaudRate = DEBUG_LINK_BAUD_RATE;
    uart.Init.WordLength = UART_WORDLENGTH_8B;
    uart.Init.StopBits = UART_STOPBITS_1;
    uart.Init.Parity = UART_PARITY_NONE;
    uart.Init.Mode = UART_MODE_TX_RX;
    uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart.Init.OverSampling = UART_OVERSAMPLING_16;
    uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    uart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_SWAP_INIT;
    uart.AdvancedInit.Swap = UART_ADVFEATURE_SWAP_ENABLE;
    if (HAL_UART_Init(&uart) != HAL_OK ||
        HAL_UARTEx_SetTxFifoThreshold(&uart, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK ||
        HAL_UARTEx_SetRxFifoThreshold(&uart, UART_RXFIFO_THRESHOLD_1_4) != HAL_OK ||
        HAL_UARTEx_EnableFifoMode(&uart) != HAL_OK)
    {
        return;
    }

    UART7->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF |
                 USART_ICR_ORECF | USART_ICR_IDLECF | USART_ICR_TCCF;
    SET_BIT(UART7->CR3, USART_CR3_EIE | USART_CR3_RXFTIE);
    SET_BIT(UART7->CR1, USART_CR1_IDLEIE | USART_CR1_RXNEIE_RXFNEIE);

    g_dbg_mailbox.magic = DEBUG_SWD_MAILBOX_MAGIC;
    g_dbg_mailbox.req_seq = 0U;
    g_dbg_mailbox.ack_seq = 0U;
    g_dbg_mailbox.cmd_id = 0U;

    HAL_NVIC_SetPriority(UART7_IRQn, 7U, 0U);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
    s_ready = 1U;
}

uint8_t DebugLink_IsReady(void)
{
    return s_ready;
}

uint8_t DebugLink_ShouldPublish(uint32_t now_ms)
{
    const uint16_t rate = s_report_rate_hz;
    uint32_t period_ms;

    if (s_ready == 0U || rate == 0U)
    {
        return 0U;
    }
    period_ms = 1000U / (uint32_t)rate;
    if (period_ms == 0U)
    {
        period_ms = 1U;
    }
    if ((now_ms - s_last_publish_ms) >= period_ms)
    {
        s_last_publish_ms = now_ms;
        return 1U;
    }
    return 0U;
}

uint8_t DebugLink_ConsumeActions(void)
{
    const uint32_t primask = __get_PRIMASK();
    uint8_t actions;

    /* Poll zero-halt SWD RAM mailbox in case wireless UART7 RX wire is unplugged */
    if (g_dbg_mailbox.magic == DEBUG_SWD_MAILBOX_MAGIC &&
        g_dbg_mailbox.req_seq != g_dbg_mailbox.ack_seq)
    {
        const uint32_t seq = g_dbg_mailbox.req_seq;
        const uint32_t cid = g_dbg_mailbox.cmd_id;

        if (cid == DEBUG_CMD_PING)
        {
            /* No-op: ACK via ack_seq & s_last_rx_seq */
        }
        else if (cid == DEBUG_CMD_RESET_ODOM)
        {
            s_pending_actions |= DEBUG_ACTION_RESET_ODOM;
        }
        else if (cid == DEBUG_PCMD_STOP_ABORT)
        {
            s_rx_maneuver.type = DEBUG_MANEUVER_STOP;
            s_pending_actions |= DEBUG_ACTION_MANEUVER_ABORT;
        }
        else if (cid == DEBUG_PCMD_RESET_DEFAULT)
        {
            s_pending_actions |= DEBUG_ACTION_TUNE_DEFAULT;
        }
        else if (cid == DEBUG_PCMD_SET_TUNE_PARAMS)
        {
            DebugTuneParams_t p = *(const DebugTuneParams_t *)&g_dbg_mailbox.tune;
            sanitize_tune_params(&p, 1U);
            s_rx_tune = p;
            s_pending_actions |= DEBUG_ACTION_TUNE_UPDATED;
        }
        else if (cid == DEBUG_PCMD_RUN_MANEUVER)
        {
            DebugManeuverCmd_t m = *(const DebugManeuverCmd_t *)&g_dbg_mailbox.maneuver;
            if (m.type == DEBUG_MANEUVER_STOP)
            {
                s_rx_maneuver.type = DEBUG_MANEUVER_STOP;
                s_pending_actions |= DEBUG_ACTION_MANEUVER_ABORT;
            }
            else if (m.type <= DEBUG_MANEUVER_STRAFE_ROUNDTRIP)
            {
                sanitize_maneuver_cmd(&m);
                s_rx_maneuver = m;
                s_pending_actions |= (DEBUG_ACTION_RESET_ODOM | DEBUG_ACTION_MANEUVER_NEW);
            }
        }
        s_last_rx_seq = (uint16_t)(seq & 0xFFFFU);
        ++s_rx_cmd_count;
        g_dbg_mailbox.ack_seq = seq;
    }

    __disable_irq();
    actions = s_pending_actions;
    s_pending_actions = 0U;
    __set_PRIMASK(primask);
    return actions;
}

void DebugLink_GetTuneParams(DebugTuneParams_t *out)
{
    const uint32_t primask = __get_PRIMASK();
    if (out == NULL)
    {
        return;
    }
    __disable_irq();
    *out = s_rx_tune;
    __set_PRIMASK(primask);
}

void DebugLink_GetManeuverCmd(DebugManeuverCmd_t *out)
{
    const uint32_t primask = __get_PRIMASK();
    if (out == NULL)
    {
        return;
    }
    __disable_irq();
    *out = s_rx_maneuver;
    __set_PRIMASK(primask);
}

uint8_t DebugLink_PublishFrame(DebugWireFrameV4_t *frame)
{
    uint32_t primask;

    if (s_ready == 0U || frame == NULL)
    {
        return 0U;
    }
    if (s_tx_busy != 0U)
    {
        if ((frame->tick_ms - s_tx_started_ms) < 50U)
        {
            ++s_dropped_frames;
            return 0U;
        }
        CLEAR_BIT(UART7->CR3, USART_CR3_TXFTIE);
        CLEAR_BIT(UART7->CR1, USART_CR1_TCIE);
        s_tx_busy = 0U;
    }

    ++s_sequence;
    frame->magic = DEBUG_LINK_MAGIC;
    frame->version = DEBUG_LINK_VERSION_V4;
    frame->size = (uint16_t)sizeof(DebugWireFrameV4_t);
    frame->sequence = s_sequence;
    frame->dropped_frames = s_dropped_frames;
    frame->ext.report_rate_hz = s_report_rate_hz;
    frame->ext.rx_cmd_count = s_rx_cmd_count;
    frame->ext.last_rx_seq = s_last_rx_seq;
    frame->ext.rx_crc_errors = s_rx_crc_errors;
    frame->crc16 = Crc16_Mcrf4xx((const uint8_t *)frame, sizeof(DebugWireFrameV4_t) - 2U);

    memcpy(s_tx_buf, frame, sizeof(DebugWireFrameV4_t));

    primask = __get_PRIMASK();
    __disable_irq();
    s_tx_pos = 0U;
    s_tx_len = (uint16_t)sizeof(DebugWireFrameV4_t);
    s_tx_busy = 1U;
    s_tx_started_ms = frame->tick_ms;
    UART7->ICR = USART_ICR_TCCF;
    tx_fill_fifo();
    if (s_tx_pos < s_tx_len)
    {
        SET_BIT(UART7->CR3, USART_CR3_TXFTIE);
    }
    __set_PRIMASK(primask);
    return 1U;
}

void UART7_IRQHandler(void)
{
    uint8_t guard;

    if ((UART7->ISR & USART_ISR_IDLE) != 0U)
    {
        UART7->ICR = USART_ICR_IDLECF;
    }

    for (guard = 0U; guard < 16U; ++guard)
    {
        const uint32_t isr = UART7->ISR;
        if ((isr & UART7_ERRORS) != 0U)
        {
            UART7->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
            UART7->RQR = USART_RQR_RXFRQ;
            s_rx_used = 0U;
            ++s_rx_crc_errors;
            break;
        }
        if ((isr & USART_ISR_RXNE_RXFNE) == 0U)
        {
            break;
        }
        rx_accept_byte((uint8_t)UART7->RDR);
    }

    if (s_tx_busy != 0U)
    {
        if (s_tx_pos < s_tx_len && (UART7->ISR & USART_ISR_TXE_TXFNF) != 0U)
        {
            tx_fill_fifo();
        }
        else if (s_tx_pos >= s_tx_len && (UART7->ISR & USART_ISR_TC) != 0U)
        {
            UART7->ICR = USART_ICR_TCCF;
            CLEAR_BIT(UART7->CR1, USART_CR1_TCIE);
            s_tx_busy = 0U;
        }
    }
    else
    {
        CLEAR_BIT(UART7->CR3, USART_CR3_TXFTIE);
        CLEAR_BIT(UART7->CR1, USART_CR1_TCIE);
    }
}
