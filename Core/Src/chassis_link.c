#include "chassis_link.h"

#include <string.h>
#include "chassis_config.h"
#include "main.h"

#define DBUS_FRAME_BYTES 18U
#define DBUS_STICK_CENTER 1024
#define CAN1_RX_FIFO_SIZE 32U
#define C620_WHEEL_COMMAND_ID 0x200U
#define DM_STATUS_REQUEST_ID 0x7FFU
#define DM_STATUS_REQUEST_CODE 0xCCU
#define CAMERA_YAW_ACTIVE (CHASSIS_CAMERA_YAW_ENABLE && !CHASSIS_PI_TUNING_ENABLE)

static FDCAN_HandleTypeDef s_can;
static UART_HandleTypeDef s_uart;
static uint8_t s_uart_data[32];
static uint8_t s_ready;
static ChassisRemote_t s_remote;
static uint32_t s_remote_tick;
static ChassisCanFrame_t s_can_nodes[CHASSIS_CAN_NODES];
static uint8_t s_can_count;
static uint8_t s_stop_pending;
static uint32_t s_busoff_recover_tick;

#if CAMERA_YAW_ACTIVE
#define DM_READ_REGISTER 0x33U
#define DM_REGISTER_MODE 0x0AU
#define DM_REGISTER_PMAX 0x15U
#define DM_MODE_MIT 1U
#define DM_CAMERA_CHECK_PERIOD_MS 100U
#define DM_CAMERA_CONFIG_MAX_AGE_MS 2000U
#define DM_ENABLE 0xFCU
#define DM_DISABLE 0xFDU
#define DM_MIT_ZERO_SIGNED 2048U

static struct
{
    uint32_t mode;
    uint32_t mode_tick;
    float pmax;
    uint32_t pmax_tick;
} s_camera_config;
static uint8_t s_camera_stop_pending;
#endif

static uint8_t init_can(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_HSE);
    __HAL_RCC_FDCAN_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOD, &gpio);

    s_can.Instance = FDCAN1;
    s_can.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    s_can.Init.Mode = FDCAN_MODE_NORMAL;
    s_can.Init.AutoRetransmission = DISABLE;
    s_can.Init.TransmitPause = DISABLE;
    s_can.Init.ProtocolException = DISABLE;
    s_can.Init.NominalPrescaler = 2U;
    s_can.Init.NominalSyncJumpWidth = 2U;
    s_can.Init.NominalTimeSeg1 = 9U;
    s_can.Init.NominalTimeSeg2 = 2U;
    s_can.Init.DataPrescaler = 1U;
    s_can.Init.DataSyncJumpWidth = 1U;
    s_can.Init.DataTimeSeg1 = 1U;
    s_can.Init.DataTimeSeg2 = 1U;
    s_can.Init.MessageRAMOffset = 512U;
    s_can.Init.RxFifo0ElmtsNbr = CAN1_RX_FIFO_SIZE;
    s_can.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
    s_can.Init.TxBuffersNbr = CAMERA_YAW_ACTIVE ? 3U : 2U;
    s_can.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    s_can.Init.TxElmtSize = FDCAN_DATA_BYTES_8;

    return (HAL_FDCAN_Init(&s_can) == HAL_OK &&
            HAL_FDCAN_ConfigGlobalFilter(&s_can, FDCAN_ACCEPT_IN_RX_FIFO0,
                FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
            HAL_FDCAN_Start(&s_can) == HAL_OK) ? 1U : 0U;
}

static uint8_t init_remote(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_UART5_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_2;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF8_UART5;
    HAL_GPIO_Init(GPIOD, &gpio);

    /* The external DBUS input is inverted by the board before PD2. */
    s_uart.Instance = UART5;
    s_uart.Init.BaudRate = 100000U;
    s_uart.Init.WordLength = UART_WORDLENGTH_9B;
    s_uart.Init.StopBits = UART_STOPBITS_1;
    s_uart.Init.Parity = UART_PARITY_EVEN;
    s_uart.Init.Mode = UART_MODE_RX;
    s_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    s_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    s_uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&s_uart) != HAL_OK ||
        HAL_UARTEx_ReceiveToIdle_IT(&s_uart, s_uart_data, sizeof(s_uart_data)) != HAL_OK)
    {
        return 0U;
    }

    HAL_NVIC_SetPriority(UART5_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
    return 1U;
}

void ChassisLink_Init(void)
{
    if (init_can() != 0U)
    {
        s_ready |= CHASSIS_LINK_CAN_READY;
    }
    if (init_remote() != 0U)
    {
        s_ready |= CHASSIS_LINK_REMOTE_READY;
    }
}

void ChassisLink_UartIrq(void)
{
    HAL_UART_IRQHandler(&s_uart);
}

uint8_t ChassisLink_DecodeRemote(const uint8_t *data, uint16_t len, ChassisRemote_t *out)
{
    uint16_t raw[4];
    uint8_t high, low, i;

    if (data == NULL || out == NULL || len != DBUS_FRAME_BYTES)
    {
        return 0U;
    }

    raw[0] = (uint16_t)(data[0] | (data[1] << 8));
    raw[1] = (uint16_t)((data[1] >> 3) | (data[2] << 5));
    raw[2] = (uint16_t)((data[2] >> 6) | (data[3] << 2) | (data[4] << 10));
    raw[3] = (uint16_t)((data[4] >> 1) | (data[5] << 7));
    high = (data[5] >> 6U) & 3U;
    low = (data[5] >> 4U) & 3U;

    if (high == 0U || low == 0U)
    {
        return 0U;
    }
    for (i = 0U; i < 4U; ++i)
    {
        raw[i] &= 0x7FFU;
        if (raw[i] < DBUS_STICK_CENTER - CHASSIS_REMOTE_STICK_MAX ||
            raw[i] > DBUS_STICK_CENTER + CHASSIS_REMOTE_STICK_MAX)
        {
            return 0U;
        }
    }
    for (i = 0U; i < 4U; ++i)
    {
        out->channels[i] = (int16_t)(raw[i] - DBUS_STICK_CENTER);
    }
    out->switch_high = high;
    out->switch_low = low;
    return 1U;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart != &s_uart)
    {
        return;
    }
    if (uart->ErrorCode == HAL_UART_ERROR_NONE &&
        ChassisLink_DecodeRemote(s_uart_data, size, &s_remote) != 0U)
    {
        s_remote.frames++;
        s_remote_tick = HAL_GetTick();
        s_remote.online = 1U;
    }
    else
    {
        s_remote.rejected++;
        s_remote.online = 0U;
    }
    if (HAL_UARTEx_ReceiveToIdle_IT(uart, s_uart_data, sizeof(s_uart_data)) != HAL_OK)
    {
        s_remote.online = 0U;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &s_uart)
    {
        s_remote.online = 0U;
        s_remote.rejected++;
        (void)HAL_UART_AbortReceive(uart);
        (void)HAL_UARTEx_ReceiveToIdle_IT(uart, s_uart_data, sizeof(s_uart_data));
    }
}

void ChassisLink_GetRemote(ChassisRemote_t *out)
{
    const uint32_t primask = __get_PRIMASK();
    uint32_t age;

    __disable_irq();
    *out = s_remote;
    age = HAL_GetTick() - s_remote_tick;
    __set_PRIMASK(primask);
    if (age >= CHASSIS_REMOTE_TIMEOUT_MS)
    {
        out->online = 0U;
    }
}

#if CAMERA_YAW_ACTIVE
static uint8_t read_camera_config_reply(uint32_t id, uint32_t length, const uint8_t data[8])
{
    uint32_t bits;

    if (id != CHASSIS_YAW_FEEDBACK_ID || length != FDCAN_DLC_BYTES_8 ||
        data[0] != (CHASSIS_YAW_MOTOR_ID & 0xFFU) ||
        data[1] != (CHASSIS_YAW_MOTOR_ID >> 8U) || data[2] != DM_READ_REGISTER ||
        (data[3] != DM_REGISTER_MODE && data[3] != DM_REGISTER_PMAX))
    {
        return 0U;
    }

    bits = (uint32_t)data[4] | ((uint32_t)data[5] << 8U) |
           ((uint32_t)data[6] << 16U) | ((uint32_t)data[7] << 24U);
    if (data[3] == DM_REGISTER_MODE)
    {
        s_camera_config.mode = bits;
        s_camera_config.mode_tick = HAL_GetTick();
    }
    else
    {
        memcpy(&s_camera_config.pmax, &bits, sizeof(bits));
        s_camera_config.pmax_tick = HAL_GetTick();
    }
    return 1U;
}
#endif

void ChassisLink_PollCan(void)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64];
    uint8_t remaining = CAN1_RX_FIFO_SIZE;

    if ((s_ready & CHASSIS_LINK_CAN_READY) == 0U)
    {
        return;
    }
    if (ChassisLink_CanBusOff() != 0U)
    {
        const uint32_t now = HAL_GetTick();
        if (now - s_busoff_recover_tick >= 200U)
        {
            s_busoff_recover_tick = now;
            /* Clear CCCR.INIT to start STM32H7 FDCAN hardware Bus-Off recovery. */
            CLEAR_BIT(s_can.Instance->CCCR, FDCAN_CCCR_INIT);
        }
        return;
    }
    while (remaining-- != 0U && HAL_FDCAN_GetRxFifoFillLevel(&s_can, FDCAN_RX_FIFO0) != 0U)
    {
        uint8_t slot = 0U;
        uint32_t primask;
        ChassisCanFrame_t *node;

        if (HAL_FDCAN_GetRxMessage(&s_can, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            break;
        }
        if (header.FDFormat != FDCAN_CLASSIC_CAN || header.IdType != FDCAN_STANDARD_ID ||
            header.RxFrameType != FDCAN_DATA_FRAME || header.DataLength > FDCAN_DLC_BYTES_8)
        {
            continue;
        }
#if CAMERA_YAW_ACTIVE
        /* Register replies and encoder feedback use the same arbitration ID. */
        if (read_camera_config_reply(header.Identifier, header.DataLength, data) != 0U)
        {
            continue;
        }
#endif
        while (slot < s_can_count && s_can_nodes[slot].id != header.Identifier)
        {
            slot++;
        }
        if (slot == CHASSIS_CAN_NODES)
        {
            continue;
        }

        /* USB may ask for a snapshot while this task updates a slot. */
        primask = __get_PRIMASK();
        __disable_irq();
        node = &s_can_nodes[slot];
        node->id = (uint16_t)header.Identifier;
        node->len = (uint8_t)header.DataLength;
        memcpy(node->data, data, node->len);
        node->frames++;
        node->last_tick = HAL_GetTick();
        if (slot == s_can_count)
        {
            s_can_count++;
        }
        __set_PRIMASK(primask);
    }
}

uint8_t ChassisLink_GetCanNodes(ChassisCanFrame_t out[CHASSIS_CAN_NODES])
{
    /* USB IRQ is the only caller. The task that updates the table is paused. */
    memcpy(out, s_can_nodes, s_can_count * sizeof(*out));
    return s_can_count;
}

uint8_t ChassisLink_FindCanNode(uint16_t id, ChassisCanFrame_t *out)
{
    uint8_t i;

    for (i = 0U; i < s_can_count; ++i)
    {
        if (s_can_nodes[i].id == id)
        {
            *out = s_can_nodes[i];
            return 1U;
        }
    }
    return 0U;
}

uint8_t ChassisLink_GetYaw(ChassisYawFeedback_t *out)
{
    const uint32_t now = HAL_GetTick();
    uint8_t i, matches = 0U;

    for (i = 0U; i < s_can_count; ++i)
    {
        const ChassisCanFrame_t *node = &s_can_nodes[i];
        const uint8_t status = node->data[0] >> 4U;

        if (node->len != 8U || now - node->last_tick >= CHASSIS_CAN_TIMEOUT_MS ||
            (node->id >= 0x200U && node->id <= 0x204U) ||
            node->id == DM_STATUS_REQUEST_ID ||
            (CHASSIS_YAW_FEEDBACK_ID <= 0x7FFU && node->id != CHASSIS_YAW_FEEDBACK_ID) ||
            (node->data[0] & 0x0FU) != (CHASSIS_YAW_MOTOR_ID & 0x0FU) ||
            (status > 1U && (status < 8U || status > 14U)))
        {
            continue;
        }
        out->feedback_id = node->id;
        out->status = status;
        out->position_raw = (uint16_t)(((uint16_t)node->data[1] << 8U) | node->data[2]);
        matches++;
    }
    return matches == 1U ? 1U : 0U;
}

void ChassisLink_RequestYaw(void)
{
    uint8_t request[8] = {
        CHASSIS_YAW_MOTOR_ID & 0xFFU, CHASSIS_YAW_MOTOR_ID >> 8U, DM_STATUS_REQUEST_CODE
    };
    static const FDCAN_TxHeaderTypeDef header = {
        .Identifier = DM_STATUS_REQUEST_ID,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_8,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    };

    if (ChassisLink_CanBusOff() != 0U ||
        HAL_FDCAN_IsTxBufferMessagePending(&s_can, FDCAN_TX_BUFFER1) != 0U)
    {
        return;
    }
#if CAMERA_YAW_ACTIVE
    {
        static uint32_t last_read;
        static uint8_t next_register = DM_REGISTER_MODE;
        const uint32_t now = HAL_GetTick();

        if (now - last_read >= DM_CAMERA_CHECK_PERIOD_MS)
        {
            request[2] = DM_READ_REGISTER;
            request[3] = next_register;
            next_register = next_register == DM_REGISTER_MODE ? DM_REGISTER_PMAX : DM_REGISTER_MODE;
            last_read = now;
        }
    }
#endif
    if (HAL_FDCAN_AddMessageToTxBuffer(&s_can, &header, request, FDCAN_TX_BUFFER1) == HAL_OK)
    {
        (void)HAL_FDCAN_EnableTxBufferRequest(&s_can, FDCAN_TX_BUFFER1);
    }
}

#if CAMERA_YAW_ACTIVE
uint8_t ChassisLink_CameraYawReady(uint32_t now)
{
    const float pmax = s_camera_config.pmax;
    return s_camera_config.mode == DM_MODE_MIT &&
           pmax >= CHASSIS_YAW_POSITION_MAX_RAD - 0.001f &&
           pmax <= CHASSIS_YAW_POSITION_MAX_RAD + 0.001f &&
           now - s_camera_config.mode_tick < DM_CAMERA_CONFIG_MAX_AGE_MS &&
           now - s_camera_config.pmax_tick < DM_CAMERA_CONFIG_MAX_AGE_MS;
}

uint8_t ChassisLink_CameraYawTxComplete(void)
{
    /* TXBTO is cleared when a new transmission is requested for this buffer. */
    return (s_can.Instance->TXBTO & FDCAN_TX_BUFFER2) != 0U;
}

static uint8_t send_camera_yaw(const uint8_t payload[8], uint8_t stop)
{
    static const FDCAN_TxHeaderTypeDef header = {
        .Identifier = CHASSIS_YAW_MOTOR_ID,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_8,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    };

    if (ChassisLink_CanBusOff() != 0U)
    {
        return 0U;
    }
    if (HAL_FDCAN_IsTxBufferMessagePending(&s_can, FDCAN_TX_BUFFER2) != 0U)
    {
        if (stop != 0U && s_camera_stop_pending == 0U)
        {
            (void)HAL_FDCAN_AbortTxRequest(&s_can, FDCAN_TX_BUFFER2);
        }
        return 0U;
    }
    s_camera_stop_pending = stop;
    return HAL_FDCAN_AddMessageToTxBuffer(&s_can, &header, payload, FDCAN_TX_BUFFER2) == HAL_OK &&
           HAL_FDCAN_EnableTxBufferRequest(&s_can, FDCAN_TX_BUFFER2) == HAL_OK;
}

uint8_t ChassisLink_SetCameraYawEnabled(uint8_t enabled)
{
    const uint8_t request[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU,
                                enabled != 0U ? DM_ENABLE : DM_DISABLE};
    return send_camera_yaw(request, enabled == 0U);
}

uint8_t ChassisLink_SendCameraYawPosition(uint16_t position_raw)
{
    const uint16_t kp = (uint16_t)(CHASSIS_CAMERA_YAW_KP * 4095.0f / 500.0f + 0.5f);
    const uint16_t kd = (uint16_t)(CHASSIS_CAMERA_YAW_KD * 4095.0f / 5.0f + 0.5f);
    const uint8_t request[8] = {
        (uint8_t)(position_raw >> 8U), (uint8_t)position_raw,
        (uint8_t)(DM_MIT_ZERO_SIGNED >> 4U), (uint8_t)(kp >> 8U), (uint8_t)kp,
        (uint8_t)(kd >> 4U), (uint8_t)(((kd & 0x0FU) << 4U) | (DM_MIT_ZERO_SIGNED >> 8U)),
        (uint8_t)DM_MIT_ZERO_SIGNED,
    };
    return send_camera_yaw(request, 0U);
}
#endif

uint8_t ChassisLink_GetReady(void)
{
    return s_ready;
}

uint8_t ChassisLink_CanBusOff(void)
{
    FDCAN_ProtocolStatusTypeDef protocol;

    return ((s_ready & CHASSIS_LINK_CAN_READY) == 0U ||
            HAL_FDCAN_GetProtocolStatus(&s_can, &protocol) != HAL_OK ||
            protocol.BusOff != 0U) ? 1U : 0U;
}

uint8_t ChassisLink_SendWheels(const uint8_t payload[8], uint8_t stop)
{
    static const FDCAN_TxHeaderTypeDef header = {
        .Identifier = C620_WHEEL_COMMAND_ID,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_8,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    };

    if ((s_ready & CHASSIS_LINK_CAN_READY) == 0U)
    {
        return 0U;
    }
    if (HAL_FDCAN_IsTxBufferMessagePending(&s_can, FDCAN_TX_BUFFER0) != 0U)
    {
        if (stop != 0U && s_stop_pending == 0U)
        {
            (void)HAL_FDCAN_AbortTxRequest(&s_can, FDCAN_TX_BUFFER0);
        }
        return 0U;
    }

    s_stop_pending = stop;
    return (HAL_FDCAN_AddMessageToTxBuffer(&s_can, &header, payload, FDCAN_TX_BUFFER0) == HAL_OK &&
            HAL_FDCAN_EnableTxBufferRequest(&s_can, FDCAN_TX_BUFFER0) == HAL_OK) ? 1U : 0U;
}
