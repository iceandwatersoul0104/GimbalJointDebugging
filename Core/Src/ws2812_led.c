#include "ws2812_led.h"

#include <stdbool.h>
#include "main.h"

/* DM-MC02 / CtrBoard-H7 V1.0 onboard WS2812B RGB LED on PA7 (SPI6_MOSI, AF8).
   SPI6 kernel clock = HSE (24 MHz), prescaler /8 -> 3.000 MHz (333.3 ns per SPI bit).
   4 SPI bits per WS2812 bit (1.333 us period = 750 kHz):
     WS2812 '0' -> 0b1000 (T0H = 333 ns, T0L = 1000 ns)
     WS2812 '1' -> 0b1110 (T1H = 1000 ns, T1L = 333 ns)
   1 LED = 24 GRB bits = 12 encoded bytes + 1 leading 0x00 + 1 trailing 0x00 = 14 bytes,
   which fits completely inside STM32H7 SPI6's 16-byte hardware TXFIFO (<0.5 us CPU, non-blocking). */

#define WS2812_FRAME_BYTES     14U
#define WS2812_UPDATE_MS       20U   /* 50 Hz refresh (>50 us idle LOW guarantees WS2812 reset latch) */
#define WS2812_MAX_BRIGHTNESS  42U   /* Comfortable indoor/field brightness (0..255) */

static bool s_led_ready;
static bool s_tx_started;
static uint32_t s_last_update_ms;

static void encode_byte_4bit(uint8_t val, uint8_t out[4])
{
    uint8_t i;
    for (i = 0U; i < 4U; ++i)
    {
        const uint8_t b_hi = (uint8_t)((val >> (7U - 2U * i)) & 1U);
        const uint8_t b_lo = (uint8_t)((val >> (6U - 2U * i)) & 1U);
        const uint8_t nib_hi = b_hi ? 0xE0U : 0x80U;
        const uint8_t nib_lo = b_lo ? 0x0EU : 0x08U;
        out[i] = (uint8_t)(nib_hi | nib_lo);
    }
}

void Ws2812Led_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_SPI6_CONFIG(RCC_SPI6CLKSOURCE_HSE);
    __HAL_RCC_SPI6_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF8_SPI6;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* Reset and configure SPI6 in simplex TX-only master mode at 24 MHz / 8 = 3.0 MHz.
       IMPORTANT on STM32H7: set SSI=1 BEFORE setting MASTER+SSM in CFG2 to avoid instant MODF! */
    SPI6->CR1 = SPI_CR1_SSI;
    SPI6->CFG1 = SPI_CFG1_MBR_1 | (7U << SPI_CFG1_DSIZE_Pos); /* /8, 8-bit frame, FTHLV=1 */
    SPI6->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_COMM_0 | SPI_CFG2_AFCNTR;
    SPI6->IFCR = 0x0FF8U;

    s_led_ready = true;
    s_tx_started = false;
    s_last_update_ms = 0U;
    Ws2812Led_SetRgb(0U, 0U, 0U);
}

void Ws2812Led_SetRgb(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t buf[WS2812_FRAME_BYTES];
    uint8_t i;

    if (!s_led_ready)
    {
        return;
    }
    if (s_tx_started && (SPI6->SR & SPI_SR_EOT) == 0U)
    {
        return; /* Previous 37 us transfer still shifting out; never block 1 kHz loop */
    }

    buf[0] = 0x00U;
    encode_byte_4bit(g, &buf[1]); /* WS2812B wire order is G-R-B */
    encode_byte_4bit(r, &buf[5]);
    encode_byte_4bit(b, &buf[9]);
    buf[13] = 0x00U;

    SPI6->CR1 &= ~SPI_CR1_SPE;
    SPI6->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_UDRC | SPI_IFCR_OVRC;
    SPI6->CR2 = WS2812_FRAME_BYTES;
    SPI6->CR1 |= SPI_CR1_SPE;
    SPI6->CR1 |= SPI_CR1_CSTART;

    for (i = 0U; i < WS2812_FRAME_BYTES; ++i)
    {
        uint32_t guard = 2000U;
        while ((SPI6->SR & SPI_SR_TXP) == 0U && guard-- > 0U)
        {
        }
        *((volatile uint8_t *)&SPI6->TXDR) = buf[i];
    }
    s_tx_started = true;
}

void Ws2812Led_UpdateStatus(uint32_t now_ms, Ws2812Status_t status)
{
    const uint8_t hi = WS2812_MAX_BRIGHTNESS;
    uint8_t r = 0U;
    uint8_t g = 0U;
    uint8_t b = 0U;

    if (!s_led_ready || (now_ms - s_last_update_ms) < WS2812_UPDATE_MS)
    {
        return;
    }
    s_last_update_ms = now_ms;

    switch (status)
    {
    case LED_STATUS_ESTOP:
        /* Solid RED */
        r = hi;
        break;

    case LED_STATUS_RC_OFFLINE:
    {
        /* Smooth 0.5 Hz breathing RED (2000 ms period) */
        const uint32_t phase = now_ms % 2000U;
        const uint32_t tri = (phase < 1000U) ? phase : (2000U - phase);
        r = (uint8_t)(2U + (tri * (uint32_t)(hi - 2U)) / 1000U);
        break;
    }

    case LED_STATUS_FAULT:
        /* Fast 5 Hz alternating RED <-> YELLOW */
        if (((now_ms / 100U) & 1U) == 0U)
        {
            r = hi;
        }
        else
        {
            r = hi;
            g = (uint8_t)((hi * 3U) / 4U);
        }
        break;

    case LED_STATUS_MANUAL_NORMAL:
        /* Solid GREEN */
        g = hi;
        break;

    case LED_STATUS_MANUAL_SPINTOP:
        /* Fast 4 Hz blinking CYAN */
        if (((now_ms / 125U) & 1U) == 0U)
        {
            g = hi;
            b = hi;
        }
        break;

    case LED_STATUS_NAV_STANDBY:
        /* Slow 1 Hz blinking BLUE (in CL+ATTI waiting for host enable) */
        if (((now_ms / 500U) & 1U) == 0U)
        {
            b = hi;
        }
        break;

    case LED_STATUS_NAV_HOLD:
        /* Solid BLUE (radar nav HOLD active) */
        b = hi;
        break;

    case LED_STATUS_NAV_PATROL:
        /* 2 Hz blinking MAGENTA (radar nav PATROL active) */
        if (((now_ms / 250U) & 1U) == 0U)
        {
            r = hi;
            b = hi;
        }
        break;

    case LED_STATUS_NAV_SPINTOP:
        /* Fast 5 Hz alternating MAGENTA <-> CYAN (radar nav + independent chassis spin) */
        if (((now_ms / 100U) & 1U) == 0U)
        {
            r = hi;
            b = hi;
        }
        else
        {
            g = hi;
            b = hi;
        }
        break;

    case LED_STATUS_VISION_IDLE:
        /* Slow 1 Hz blinking YELLOW */
        if (((now_ms / 500U) & 1U) == 0U)
        {
            r = hi;
            g = (uint8_t)((hi * 3U) / 4U);
        }
        break;

    case LED_STATUS_VISION_TRACK:
        /* Solid YELLOW */
        r = hi;
        g = (uint8_t)((hi * 3U) / 4U);
        break;

    default:
        break;
    }

    Ws2812Led_SetRgb(r, g, b);
}
