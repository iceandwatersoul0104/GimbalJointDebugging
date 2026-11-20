/**
  ******************************************************************************
  * @file    bsp_can.h
  * @brief   FDCAN2 transport layer: one queue, one ISR, no protocol knowledge.
  *
  * Design rule: the interrupt handler does nothing but copy whole frames into
  * a FreeRTOS queue. Everything that costs more than a few dozen cycles
  * (parsing, scaling, state machines) runs in a task instead.
  ******************************************************************************
  */

#ifndef __BSP_CAN_H__
#define __BSP_CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "cmsis_os.h"

/* Deep enough to absorb a burst of motor replies while CanRx task is
   preempted by the 1 kHz control loop. 8 frames/motor/ms would overflow;
   real traffic is 4 frames per millisecond at most. */
#define BSP_CAN2_RX_QUEUE_LEN   32U

/* One received classic CAN frame, flattened so it can travel through a queue
   without carrying HAL handle pointers. */
typedef struct
{
  uint32_t id;
  uint32_t rx_tick;  /* RTOS tick sampled when dequeued from the hardware FIFO */
  uint8_t  data[8];
  uint8_t  len;
  uint8_t  is_ext;
} BSP_CAN_Frame_t;

extern osMessageQueueId_t can2_rx_queue;

/* Must be called after osKernelInitialize(): the queue comes from the
   FreeRTOS heap, which does not exist before that point. */
HAL_StatusTypeDef BSP_CAN2_Start(void);

/* Queue one classic frame. Returns HAL_OK when the frame was accepted into the
   Tx FIFO -- that is *not* proof it reached the bus; CAN needs a peer to ACK. */
HAL_StatusTypeDef BSP_CAN2_Send(uint32_t id, const uint8_t *data, uint8_t len,
                                uint8_t is_ext);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_CAN_H__ */
