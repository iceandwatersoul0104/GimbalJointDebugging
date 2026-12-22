#ifndef WS2812_LED_H
#define WS2812_LED_H

#include <stdint.h>

typedef enum
{
    LED_STATUS_ESTOP = 0U,        /* HL E-Stop / watchdog halt: solid RED                 */
    LED_STATUS_RC_OFFLINE,        /* RC off / lost: slow breathing RED (0.5 Hz)           */
    LED_STATUS_FAULT,             /* Hardware / V2 protocol fault: fast RED<->YELLOW (5Hz)*/
    LED_STATUS_MANUAL_NORMAL,     /* CL + UP normal manual drive: solid GREEN             */
    LED_STATUS_MANUAL_SPINTOP,    /* CL + MID manual spintop: fast blink CYAN (4 Hz)      */
    LED_STATUS_NAV_STANDBY,       /* CL + ATTI radar nav idle/STOP: slow blink BLUE (1Hz) */
    LED_STATUS_NAV_HOLD,          /* CL + ATTI radar nav HOLD active: solid BLUE          */
    LED_STATUS_NAV_PATROL,        /* CL + ATTI radar nav PATROL active: blink MAGENTA(2Hz)*/
    LED_STATUS_NAV_SPINTOP,       /* CL + ATTI radar nav + chassis spin: fast MAGENTA<->CYAN */
    LED_STATUS_VISION_IDLE,       /* OFF vision standby: slow blink YELLOW (1 Hz)         */
    LED_STATUS_VISION_TRACK       /* OFF vision locked: solid YELLOW                      */
} Ws2812Status_t;

void Ws2812Led_Init(void);
void Ws2812Led_SetRgb(uint8_t r, uint8_t g, uint8_t b);
void Ws2812Led_UpdateStatus(uint32_t now_ms, Ws2812Status_t status);

#endif /* WS2812_LED_H */
