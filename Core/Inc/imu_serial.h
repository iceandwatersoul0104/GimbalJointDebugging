#ifndef IMU_SERIAL_H
#define IMU_SERIAL_H

#include <stdint.h>

typedef struct
{
    uint32_t ready;
    uint32_t rx_bytes;
    uint32_t valid_frames;
    uint32_t rejected_frames;
    uint32_t uart_errors;
    uint32_t last_rx_ms;
    int32_t roll_mdeg;
    int32_t pitch_mdeg;
    int32_t yaw_mdeg;
    int32_t gyro_z_mdegs;
    float gyro_dps[3];
    float accel_mps2[3];
    float temp_c;
} ImuSerialSample_t;

void ImuSerial_Init(void);
void ImuSerial_GetSample(ImuSerialSample_t *out);
void USART10_IRQHandler(void);

#endif
