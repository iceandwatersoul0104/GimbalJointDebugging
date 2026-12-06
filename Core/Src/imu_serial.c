#include "imu_serial.h"

#include <string.h>
#include "main.h"

#define HI91_PAYLOAD_BYTES 76U
#define HI91_FRAME_BYTES (HI91_PAYLOAD_BYTES + 6U)
#define IMU_UART_BAUD 921600U  /* Verified on the installed HI14R2. */
#define IMU_UART_ERRORS (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)

static uint8_t s_frame[HI91_FRAME_BYTES];
static uint8_t s_used;
static volatile ImuSerialSample_t s_imu_sample;

static uint16_t crc16_update(uint16_t crc, const uint8_t *data, uint8_t length)
{
    for (uint8_t i = 0U; i < length; ++i)
    {
        crc ^= (uint16_t)data[i] << 8U;
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            const uint16_t poly = (crc & 0x8000U) != 0U ? 0x1021U : 0U;
            crc = (uint16_t)((crc << 1U) ^ poly);
        }
    }
    return crc;
}

static void reject_frame(void)
{
    ++s_imu_sample.rejected_frames;
    /* Preserve the next possible header, including a trailing 0x5A. */
    for (uint8_t i = 1U; i < s_used; ++i)
    {
        if (s_frame[i] == 0x5AU && (i + 1U == s_used || s_frame[i + 1U] == 0xA5U))
        {
            s_used -= i;
            memmove(s_frame, &s_frame[i], s_used);
            return;
        }
    }
    s_used = 0U;
}

static uint8_t publish_hi91(void)
{
    const uint16_t expected = (uint16_t)s_frame[4] | ((uint16_t)s_frame[5] << 8U);
    uint16_t crc = crc16_update(0U, s_frame, 4U);
    int8_t raw_temp;
    float acc_g[3];
    float gyr_dps[3];
    float angles[3];

    crc = crc16_update(crc, &s_frame[6], HI91_PAYLOAD_BYTES);
    if (crc != expected)
    {
        return 0U;
    }

    /* HI91 payload: temp (int8, degC) at 2; acc[3] (G) at 12; gyr[3] (deg/s) at 24; Euler[3] (deg) at 48. */
    raw_temp = (int8_t)s_frame[6U + 2U];
    memcpy(acc_g, &s_frame[6U + 12U], sizeof(acc_g));
    memcpy(gyr_dps, &s_frame[6U + 24U], sizeof(gyr_dps));
    memcpy(angles, &s_frame[6U + 48U], sizeof(angles));
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        if (!(acc_g[i] >= -32.0f && acc_g[i] <= 32.0f) ||
            !(gyr_dps[i] >= -4000.0f && gyr_dps[i] <= 4000.0f) ||
            !(angles[i] >= -360.0f && angles[i] <= 360.0f))
        {
            return 0U;
        }
    }

    s_imu_sample.roll_mdeg = (int32_t)(angles[0] * 1000.0f);
    s_imu_sample.pitch_mdeg = (int32_t)(angles[1] * 1000.0f);
    s_imu_sample.yaw_mdeg = (int32_t)(angles[2] * 1000.0f);
    s_imu_sample.gyro_z_mdegs = (int32_t)(gyr_dps[2] * 1000.0f);
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        s_imu_sample.gyro_dps[i] = gyr_dps[i];
        s_imu_sample.accel_mps2[i] = acc_g[i] * 9.80665f;
    }
    s_imu_sample.temp_c = (float)raw_temp;
    s_imu_sample.last_rx_ms = HAL_GetTick();
    ++s_imu_sample.valid_frames;
    return 1U;
}

static void accept_byte(uint8_t byte)
{
    if (s_used == 0U && byte != 0x5AU)
    {
        return;
    }

    s_frame[s_used++] = byte;
    while ((s_used >= 2U && s_frame[1] != 0xA5U) ||
           (s_used >= 4U && (s_frame[2] != HI91_PAYLOAD_BYTES || s_frame[3] != 0U)) ||
           (s_used >= 7U && s_frame[6] != 0x91U))
    {
        reject_frame();
    }

    if (s_used == HI91_FRAME_BYTES)
    {
        if (publish_hi91() != 0U)
        {
            s_used = 0U;
        }
        else
        {
            reject_frame();
        }
    }
}

void ImuSerial_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    UART_HandleTypeDef uart = {0};

    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_USART10_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_2;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Alternate = GPIO_AF4_USART10;
    HAL_GPIO_Init(GPIOE, &gpio);

    uart.Instance = USART10;
    uart.Init.BaudRate = IMU_UART_BAUD;
    uart.Init.WordLength = UART_WORDLENGTH_8B;
    uart.Init.StopBits = UART_STOPBITS_1;
    uart.Init.Parity = UART_PARITY_NONE;
    uart.Init.Mode = UART_MODE_RX;
    uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart.Init.OverSampling = UART_OVERSAMPLING_16;
    uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&uart) != HAL_OK ||
        HAL_UARTEx_SetRxFifoThreshold(&uart, UART_RXFIFO_THRESHOLD_1_4) != HAL_OK ||
        HAL_UARTEx_EnableFifoMode(&uart) != HAL_OK)
    {
        return;
    }

    s_imu_sample.ready = 1U;
    SET_BIT(USART10->CR3, USART_CR3_EIE | USART_CR3_RXFTIE);
    SET_BIT(USART10->CR1, USART_CR1_IDLEIE);
    HAL_NVIC_SetPriority(USART10_IRQn, 6U, 0U);
    HAL_NVIC_EnableIRQ(USART10_IRQn);
}

void USART10_IRQHandler(void)
{
    /* Drain the tail of a frame even when it is shorter than the FIFO threshold. */
    if ((USART10->ISR & USART_ISR_IDLE) != 0U)
    {
        USART10->ICR = USART_ICR_IDLECF;
    }
    for (uint8_t i = 0U; i < 16U; ++i)
    {
        const uint32_t state = USART10->ISR;
        if ((state & IMU_UART_ERRORS) != 0U)
        {
            USART10->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
            USART10->RQR = USART_RQR_RXFRQ;
            s_used = 0U;
            ++s_imu_sample.uart_errors;
            return;
        }
        if ((state & USART_ISR_RXNE_RXFNE) == 0U)
        {
            return;
        }
        ++s_imu_sample.rx_bytes;
        accept_byte((uint8_t)USART10->RDR);
    }
}

void ImuSerial_GetSample(ImuSerialSample_t *out)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = s_imu_sample;
    __set_PRIMASK(primask);
}
