#ifndef MOTOR_CAN_TX_H
#define MOTOR_CAN_TX_H

#include <stdbool.h>
#include "main.h"

#define MOTOR_CAN_TX_TIMEOUT_MS 20U

typedef struct
{
    uint32_t unconfirmed_since;
    bool submitted;
    bool stop;
    bool error;
} MotorCanTx_t;

static inline bool MotorCanTx_Confirmed(const MotorCanTx_t *tx,
                                        const FDCAN_HandleTypeDef *can, uint32_t buffer)
{
    return tx->submitted && (can->Instance->TXBTO & buffer) != 0U;
}

static inline bool MotorCanTx_Failed(const MotorCanTx_t *tx, const FDCAN_HandleTypeDef *can,
                                     uint32_t buffer, uint32_t now)
{
    return tx->error || (tx->submitted && !MotorCanTx_Confirmed(tx, can, buffer) &&
                         now - tx->unconfirmed_since >= MOTOR_CAN_TX_TIMEOUT_MS);
}

static inline uint8_t MotorCanTx_Send(MotorCanTx_t *tx, FDCAN_HandleTypeDef *can,
                                      const FDCAN_TxHeaderTypeDef *header,
                                      const uint8_t payload[8], uint32_t buffer, bool stop)
{
    bool confirmed;

    if (HAL_FDCAN_IsTxBufferMessagePending(can, buffer) != 0U)
    {
        if (stop && !tx->stop)
        {
            (void)HAL_FDCAN_AbortTxRequest(can, buffer);
        }
        return 0U;
    }

    confirmed = MotorCanTx_Confirmed(tx, can, buffer);
    if (HAL_FDCAN_AddMessageToTxBuffer(can, header, payload, buffer) != HAL_OK ||
        HAL_FDCAN_EnableTxBufferRequest(can, buffer) != HAL_OK)
    {
        tx->error = true;
        return 0U;
    }

    if (!tx->submitted || confirmed)
    {
        tx->unconfirmed_since = HAL_GetTick();
    }
    tx->submitted = true;
    tx->stop = stop;
    tx->error = false;
    return 1U;
}

#endif
