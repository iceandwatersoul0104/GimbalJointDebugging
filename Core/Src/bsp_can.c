/**
  ******************************************************************************
  * @file    bsp_can.c
  * @brief   FDCAN2 transport layer implementation.
  ******************************************************************************
  */

#include "bsp_can.h"

/* Defined in main.c by CubeMX. Declared here rather than in main.h so this
   file owns the dependency and a regeneration cannot silently drop it. */
extern FDCAN_HandleTypeDef hfdcan2;

osMessageQueueId_t can2_rx_queue = NULL;

/* ===================== TEMPORARY BUS SNIFF ================================ */
/* Records every distinct standard identifier seen on CAN2 so the debugger can
   reveal what is actually wired up. Delete this block plus the two uses inside
   HAL_FDCAN_RxFifo0Callback once the node IDs are known.                    */
#define CAN2_SNIFF_SLOTS   24U

volatile uint32_t can2_sniff_id[CAN2_SNIFF_SLOTS];    /* identifier           */
volatile uint32_t can2_sniff_hits[CAN2_SNIFF_SLOTS];  /* frames from that ID  */
volatile uint8_t  can2_sniff_n     = 0U;              /* slots in use         */
volatile uint32_t can2_sniff_total = 0U;              /* all frames, all IDs  */
volatile uint8_t  can2_sniff_last[CAN2_SNIFF_SLOTS][8]; /* last payload seen */
/* ========================================================================== */

HAL_StatusTypeDef BSP_CAN2_Start(void)
{
  if (can2_rx_queue == NULL)
  {
    can2_rx_queue = osMessageQueueNew(BSP_CAN2_RX_QUEUE_LEN,
                                      sizeof(BSP_CAN_Frame_t), NULL);
    if (can2_rx_queue == NULL)
    {
      return HAL_ERROR;
    }
  }

  /* Only FIFO0 fires an interrupt. FIFO1 stays unused so that a slow consumer
     cannot silently lose frames in two places at once. */
  return HAL_FDCAN_ActivateNotification(&hfdcan2,
                                        FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}

HAL_StatusTypeDef BSP_CAN2_Send(uint32_t id, const uint8_t *data, uint8_t len,
                                uint8_t is_ext)
{
  FDCAN_TxHeaderTypeDef hdr;
  uint8_t payload[8] = {0U};
  uint8_t n;
  uint8_t i;

  n = (len > 8U) ? 8U : len;

  for (i = 0U; i < n; i++)
  {
    payload[i] = data[i];
  }

  hdr.Identifier          = id;
  hdr.IdType              = (is_ext != 0U) ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
  hdr.TxFrameType         = FDCAN_DATA_FRAME;
  hdr.DataLength          = (uint32_t)n;   /* FDCAN_DLC_BYTES_n equals n */
  hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  hdr.BitRateSwitch       = FDCAN_BRS_OFF;
  hdr.FDFormat            = FDCAN_CLASSIC_CAN;
  hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  hdr.MessageMarker       = 0U;

  return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &hdr, payload);
}

/**
  * @brief  Rx FIFO 0 callback. Runs inside FDCAN2_IT0_IRQHandler.
  * @note   This overrides the __weak definition in stm32h7xx_hal_fdcan.c.
  *         Only queue insertion happens here; parsing belongs to CanRxTask.
  */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  FDCAN_RxHeaderTypeDef  rx_header;

  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
  {
    return;
  }

  if (hfdcan->Instance != FDCAN2)
  {
    return;
  }

  /* Drain in a loop: one interrupt can cover several frames when the task was
     blocked, and leaving them in the FIFO only delays the next interrupt. */
  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
  {
    BSP_CAN_Frame_t frame = {0};

    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header,
                               frame.data) != HAL_OK)
    {
      break;
    }

    if (rx_header.RxFrameType != FDCAN_DATA_FRAME)
    {
      continue;
    }

    frame.id     = rx_header.Identifier;
    frame.rx_tick = osKernelGetTickCount();
    frame.len    = (uint8_t)rx_header.DataLength;
    frame.is_ext = (rx_header.IdType == FDCAN_EXTENDED_ID) ? 1U : 0U;

    /* --- TEMPORARY BUS SNIFF: tally this identifier. Remove with the block
       at the top of this file. --- */
    can2_sniff_total++;
    {
      uint8_t slot  = 0U;
      uint8_t found = 0U;

      for (slot = 0U; slot < can2_sniff_n; slot++)
      {
        if (can2_sniff_id[slot] == frame.id)
        {
          uint8_t k;

          can2_sniff_hits[slot]++;
          for (k = 0U; k < 8U; k++)
          {
            can2_sniff_last[slot][k] = frame.data[k];
          }
          found = 1U;
          break;
        }
      }

      if ((found == 0U) && (can2_sniff_n < CAN2_SNIFF_SLOTS))
      {
        uint8_t k;

        can2_sniff_id[can2_sniff_n]   = frame.id;
        can2_sniff_hits[can2_sniff_n] = 1U;
        for (k = 0U; k < 8U; k++)
        {
          can2_sniff_last[can2_sniff_n][k] = frame.data[k];
        }
        can2_sniff_n++;
      }
    }
    /* --- end temporary sniff --- */

    /* CMSIS-RTOS2 has no *FromISR variant: osMessageQueuePut detects interrupt
       context itself, calls xQueueSendToBackFromISR and performs the yield.
       The timeout argument must be 0 when called from an ISR, otherwise the
       call is rejected as a bad parameter. */
    (void)osMessageQueuePut(can2_rx_queue, &frame, 0U, 0U);
  }
}
