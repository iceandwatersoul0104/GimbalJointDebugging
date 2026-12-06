#include "pitch_motor.h"

#include <string.h>
#include "main.h"
#include "motor_can_tx.h"
#include "vision_config.h"

#define CAN2_RX_FIFO_SIZE      16U
#define GM6020_CMD_ID_1FF      0x1FFU
#define GM6020_CMD_LIMIT       30000
#define GM6020_ENCODER_COUNTS  8192U

static FDCAN_HandleTypeDef s_can2;
static uint8_t s_ready;
static MotorCanTx_t s_tx;
static uint32_t s_busoff_recover_tick;
static uint8_t s_busoff_observed;
static PitchMotorFeedback_t s_fb;

static uint8_t pitch_can_bus_off(void);

static uint16_t read_be16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8U) | data[1]);
}

void PitchMotor_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_HSE);
    __HAL_RCC_FDCAN_CLK_ENABLE();

    /* PB5 = FDCAN2_RX, PB6 = FDCAN2_TX */
    gpio.Pin = GPIO_PIN_5 | GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF9_FDCAN2;
    HAL_GPIO_Init(GPIOB, &gpio);

    memset(&s_can2, 0, sizeof(s_can2));
    memset(&s_fb, 0, sizeof(s_fb));
    s_ready = 0U;
    s_tx = (MotorCanTx_t){0};
    s_busoff_observed = 0U;

    s_can2.Instance = FDCAN2;
    s_can2.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    s_can2.Init.Mode = FDCAN_MODE_NORMAL;
    s_can2.Init.AutoRetransmission = DISABLE;
    s_can2.Init.TransmitPause = DISABLE;
    s_can2.Init.ProtocolException = DISABLE;
    /* HSE = 24 MHz -> 24 / (2 * (1 + 9 + 2)) = 1 Mbps */
    s_can2.Init.NominalPrescaler = 2U;
    s_can2.Init.NominalSyncJumpWidth = 2U;
    s_can2.Init.NominalTimeSeg1 = 9U;
    s_can2.Init.NominalTimeSeg2 = 2U;
    s_can2.Init.DataPrescaler = 1U;
    s_can2.Init.DataSyncJumpWidth = 1U;
    s_can2.Init.DataTimeSeg1 = 1U;
    s_can2.Init.DataTimeSeg2 = 1U;
    /* FDCAN1 uses MessageRAMOffset = 512U; FDCAN2 uses 0U so they do not overlap. */
    s_can2.Init.MessageRAMOffset = 0U;
    s_can2.Init.RxFifo0ElmtsNbr = CAN2_RX_FIFO_SIZE;
    s_can2.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
    s_can2.Init.TxBuffersNbr = 1U;
    s_can2.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    s_can2.Init.TxElmtSize = FDCAN_DATA_BYTES_8;

    if (HAL_FDCAN_Init(&s_can2) == HAL_OK &&
        HAL_FDCAN_ConfigGlobalFilter(&s_can2, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) == HAL_OK &&
        HAL_FDCAN_Start(&s_can2) == HAL_OK)
    {
        s_ready = 1U;
    }
}

void PitchMotor_Poll(void)
{
    FDCAN_RxHeaderTypeDef header;
    /* HAL copies by DLC before the caller can validate the header. */
    uint8_t data[64];
    uint8_t remaining = CAN2_RX_FIFO_SIZE;

    if (s_ready == 0U)
    {
        return;
    }
    s_busoff_observed = pitch_can_bus_off();
    if (s_busoff_observed != 0U)
    {
        const uint32_t now = HAL_GetTick();

        if (HAL_FDCAN_IsTxBufferMessagePending(&s_can2, FDCAN_TX_BUFFER0) != 0U)
        {
            (void)HAL_FDCAN_AbortTxRequest(&s_can2, FDCAN_TX_BUFFER0);
            return;
        }
        if (now - s_busoff_recover_tick >= 200U)
        {
            s_busoff_recover_tick = now;
            CLEAR_BIT(s_can2.Instance->CCCR, FDCAN_CCCR_INIT);
        }
        return;
    }

    while (remaining-- != 0U && HAL_FDCAN_GetRxFifoFillLevel(&s_can2, FDCAN_RX_FIFO0) != 0U)
    {
        uint16_t raw_angle;

        if (HAL_FDCAN_GetRxMessage(&s_can2, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            break;
        }
        if (header.FDFormat != FDCAN_CLASSIC_CAN || header.IdType != FDCAN_STANDARD_ID ||
            header.RxFrameType != FDCAN_DATA_FRAME || header.DataLength != FDCAN_DLC_BYTES_8 ||
            header.Identifier != VISION_PITCH_FEEDBACK_ID)
        {
            continue;
        }

        raw_angle = read_be16(&data[0]);
        if (raw_angle >= GM6020_ENCODER_COUNTS)
        {
            continue;
        }

        s_fb.angle     = raw_angle;
        s_fb.speed_rpm = (int16_t)read_be16(&data[2]);
        s_fb.current   = (int16_t)read_be16(&data[4]);
        s_fb.temp_c    = data[6];
        s_fb.frames++;
        s_fb.last_tick = HAL_GetTick();
    }
}

uint8_t PitchMotor_IsReady(void)
{
    return s_ready;
}

static uint8_t pitch_can_bus_off(void)
{
    FDCAN_ProtocolStatusTypeDef protocol;

    return (s_ready == 0U ||
            HAL_FDCAN_GetProtocolStatus(&s_can2, &protocol) != HAL_OK ||
            protocol.BusOff != 0U) ? 1U : 0U;
}

uint8_t PitchMotor_CanBusOff(void)
{
    return s_busoff_observed != 0U || pitch_can_bus_off() != 0U;
}

uint8_t PitchMotor_GetFeedback(PitchMotorFeedback_t *out, uint32_t now_ms)
{
    if (out == NULL)
    {
        return 0U;
    }
    *out = s_fb;
    out->online = (PitchMotor_CanBusOff() == 0U &&
                   s_fb.frames != 0U &&
                   (now_ms - s_fb.last_tick) < VISION_PITCH_TIMEOUT_MS) ? 1U : 0U;
    return out->online;
}

uint8_t PitchMotor_StopConfirmed(void)
{
    return s_tx.stop && MotorCanTx_Confirmed(&s_tx, &s_can2, FDCAN_TX_BUFFER0);
}

uint8_t PitchMotor_TxFailed(uint32_t now)
{
    return MotorCanTx_Failed(&s_tx, &s_can2, FDCAN_TX_BUFFER0, now);
}

uint8_t PitchMotor_SendCommand(int16_t voltage_cmd, uint8_t stop)
{
    static const FDCAN_TxHeaderTypeDef header = {
        .Identifier = GM6020_CMD_ID_1FF,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_8,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    };
    uint8_t payload[8] = {0};
    uint8_t slot;
    uint16_t raw;

    if (s_ready == 0U || PitchMotor_CanBusOff() != 0U)
    {
        return 0U;
    }

    if (voltage_cmd > GM6020_CMD_LIMIT)
    {
        voltage_cmd = GM6020_CMD_LIMIT;
    }
    else if (voltage_cmd < -GM6020_CMD_LIMIT)
    {
        voltage_cmd = -GM6020_CMD_LIMIT;
    }

    slot = (uint8_t)(2U * (VISION_PITCH_MOTOR_CAN_ID - 1U));
    raw = (uint16_t)voltage_cmd;
    payload[slot]      = (uint8_t)(raw >> 8U);
    payload[slot + 1U] = (uint8_t)(raw & 0xFFU);

    return MotorCanTx_Send(&s_tx, &s_can2, &header, payload, FDCAN_TX_BUFFER0, stop != 0U);
}
