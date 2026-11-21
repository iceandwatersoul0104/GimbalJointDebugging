/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_can.h"
#include "motor.h"
#include "ctrl.h"
#include "chassis_control.h"
#include "chassis_link.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAN2_BENCH_ENABLE 0U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

FDCAN_HandleTypeDef hfdcan2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
/* CanRx drains can2_rx_queue and hands every frame to the motor layer.
   Priority 32 sits below the 1 kHz control loop (40) and above the default
   task (24), so a burst of feedback never starves the control path. */
osThreadId_t canRxTaskHandle;
static const osThreadAttr_t canRxTask_attributes = {
  .name = "CanRx",
  .stack_size = 512 * 4,
  .priority = (osPriority_t)32,
};

/* Position loop for pitch and yaw. Highest application priority, because a
   1 kHz period only stays accurate if nothing else preempts it, but it still
   sits below the CAN interrupt and its FromISR-safe priority level. */
osThreadId_t ctrlTaskHandle;
static const osThreadAttr_t ctrlTask_attributes = {
  .name = "Ctrl",
  .stack_size = 512 * 4,
  .priority = (osPriority_t)40,
};

static const osThreadAttr_t chassisTask_attributes = {
  .name = "Chassis",
  .stack_size = 512 * 4,
  .priority = osPriorityAboveNormal,
};

/* Slot scan for identifying which 0x1FF byte pair reaches which physical motor.
   Each of the four pairs is energised briefly on its own; the firmware records
   the peak current and net angle change seen on every logical motor. That
   removes all guessing about node numbering. Dump with _tools/read_slots.py,
   then set MOTOR_ID_TEST_ENABLE back to 0. */
#define MOTOR_ID_TEST_ENABLE   0     /* scan complete: slot 0 = yaw, 1 = pitch */
#define MOTOR_ID_TEST_LEVEL    800     /* 800/30000 * 24V ~= 0.64V: barely moves */
#define MOTOR_ID_TEST_ON_MS    400U
#define MOTOR_ID_TEST_OFF_MS   1500U

volatile int16_t can2_slot_peak[4][MOTOR_NUM];
volatile int16_t can2_slot_delta[4][MOTOR_NUM];
volatile uint8_t can2_slot_done;

#if (MOTOR_ID_TEST_ENABLE != 0)
osThreadId_t motorIdTestTaskHandle;
static const osThreadAttr_t motorIdTestTask_attributes = {
  .name = "MotorIdTest",
  .stack_size = 256 * 4,
  .priority = (osPriority_t)30,
};
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN2_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
void CanRxTask(void *argument);
#if (MOTOR_ID_TEST_ENABLE != 0)
void MotorIdTestTask(void *argument);
#endif
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN2_Init();
  /* USER CODE BEGIN 2 */
  if (CAN2_BENCH_ENABLE != 0U)
  {
    Motor_Init();
    Ctrl_Init();
  }
  ChassisLink_Init();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* Creates can2_rx_queue and enables the FIFO0 new-message interrupt.
     This must run after osKernelInitialize(), because the queue comes out of
     the FreeRTOS heap. */
  if (CAN2_BENCH_ENABLE != 0U)
  {
    (void)BSP_CAN2_Start();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  if (CAN2_BENCH_ENABLE != 0U)
  {
    canRxTaskHandle = osThreadNew(CanRxTask, NULL, &canRxTask_attributes);
    ctrlTaskHandle  = osThreadNew(Ctrl_Task, NULL, &ctrlTask_attributes);
#if (MOTOR_ID_TEST_ENABLE != 0)
    motorIdTestTaskHandle = osThreadNew(MotorIdTestTask, NULL, &motorIdTestTask_attributes);
#endif
  }
  if (osThreadNew(ChassisControl_Task, NULL, &chassisTask_attributes) == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Unreachable in a healthy build: osKernelStart() never returns. Landing
       here means the scheduler refused to start -- check the FreeRTOS heap. */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 34;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 3072;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN2_Init(void)
{

  /* USER CODE BEGIN FDCAN2_Init 0 */
#if CAN2_BENCH_ENABLE != 0U
  /* FDCAN kernel clock must be HSE (24MHz). PLL1Q runs at 137.5MHz, which is
     137.5 time quanta per 1Mbps bit and therefore cannot be divided exactly. */
  __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_HSE);
  /* USER CODE END FDCAN2_Init 0 */

  /* USER CODE BEGIN FDCAN2_Init 1 */

  /* USER CODE END FDCAN2_Init 1 */
  hfdcan2.Instance = FDCAN2;
  hfdcan2.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan2.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan2.Init.AutoRetransmission = DISABLE;
  hfdcan2.Init.TransmitPause = DISABLE;
  hfdcan2.Init.ProtocolException = DISABLE;
  hfdcan2.Init.NominalPrescaler = 16;
  hfdcan2.Init.NominalSyncJumpWidth = 1;
  hfdcan2.Init.NominalTimeSeg1 = 9;
  hfdcan2.Init.NominalTimeSeg2 = 2;
  hfdcan2.Init.DataPrescaler = 1;
  hfdcan2.Init.DataSyncJumpWidth = 1;
  hfdcan2.Init.DataTimeSeg1 = 1;
  hfdcan2.Init.DataTimeSeg2 = 1;
  hfdcan2.Init.MessageRAMOffset = 0;
  hfdcan2.Init.StdFiltersNbr = 0;
  hfdcan2.Init.ExtFiltersNbr = 0;
  hfdcan2.Init.RxFifo0ElmtsNbr = 0;
  hfdcan2.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxFifo1ElmtsNbr = 0;
  hfdcan2.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxBuffersNbr = 0;
  hfdcan2.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.TxEventsNbr = 0;
  hfdcan2.Init.TxBuffersNbr = 0;
  hfdcan2.Init.TxFifoQueueElmtsNbr = 0;
  hfdcan2.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan2.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN2_Init 2 */
  /* ---- Self-healing guard ------------------------------------------------
     CubeMX currently emits an all-zero message-RAM layout (no filters, no Rx
     FIFO, no Tx queue). That initialises without error but can never move a
     single frame. Re-apply a valid layout if a regeneration wipes it again. */
  if ((hfdcan2.Init.StdFiltersNbr       == 0U) ||
      (hfdcan2.Init.ExtFiltersNbr       == 0U) ||
      (hfdcan2.Init.RxFifo0ElmtsNbr     == 0U) ||
      (hfdcan2.Init.TxFifoQueueElmtsNbr == 0U))
  {
    hfdcan2.Init.AutoRetransmission   = ENABLE;
    hfdcan2.Init.NominalPrescaler     = 2U;
    hfdcan2.Init.NominalSyncJumpWidth = 1U;
    hfdcan2.Init.NominalTimeSeg1      = 9U;
    hfdcan2.Init.NominalTimeSeg2      = 2U;
    hfdcan2.Init.StdFiltersNbr        = 2U;
    hfdcan2.Init.ExtFiltersNbr        = 2U;
    hfdcan2.Init.RxFifo0ElmtsNbr      = 16U;
    hfdcan2.Init.RxFifo1ElmtsNbr      = 16U;
    hfdcan2.Init.TxFifoQueueElmtsNbr  = 8U;
    if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
    {
      Error_Handler();
    }
  }

  /* ---- Accept every frame into Rx FIFO 0 --------------------------------
     Mask 0 compares no bits, so all IDs pass. Motors answer on standard IDs
     (DJI-style) and extended IDs (DM-style), hence both filter banks. */
  FDCAN_FilterTypeDef CAN2_Filter = {0};

  CAN2_Filter.IdType       = FDCAN_STANDARD_ID;
  CAN2_Filter.FilterIndex  = 0U;
  CAN2_Filter.FilterType   = FDCAN_FILTER_MASK;
  CAN2_Filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  CAN2_Filter.FilterID1    = 0x000U;
  CAN2_Filter.FilterID2    = 0x000U;
  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &CAN2_Filter) != HAL_OK)
  {
    Error_Handler();
  }

  CAN2_Filter.IdType       = FDCAN_EXTENDED_ID;
  CAN2_Filter.FilterIndex  = 0U;
  CAN2_Filter.FilterID1    = 0x00000000U;
  CAN2_Filter.FilterID2    = 0x00000000U;
  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &CAN2_Filter) != HAL_OK)
  {
    Error_Handler();
  }

  /* Whatever no filter claimed still lands in FIFO 0, so a bad mask can never
     silently swallow the motor's reply. */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2,
                                   FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_FILTER_REMOTE,
                                   FDCAN_FILTER_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
#endif
  /* USER CODE END FDCAN2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, Power_OUT2_EN_Pin|Power_OUT1_EN_Pin|Power_5V_EN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : Power_OUT2_EN_Pin Power_OUT1_EN_Pin Power_5V_EN_Pin */
  GPIO_InitStruct.Pin = Power_OUT2_EN_Pin|Power_OUT1_EN_Pin|Power_5V_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/**
  * @brief  Drains CAN2 receive frames and feeds the motor layer.
  * @note   Blocks on can2_rx_queue with an infinite timeout, so the task
  *         consumes no CPU while the bus is quiet. Parsing lives in motor.c;
  *         this task only moves data, which keeps it trivially fast.
  */
void CanRxTask(void *argument)
{
  BSP_CAN_Frame_t frame;

  (void)argument;

  for (;;)
  {
    if (osMessageQueueGet(can2_rx_queue, &frame, NULL, osWaitForever) == osOK)
    {
      Motor_OnFrame(&frame);
    }
  }
}

#if (MOTOR_ID_TEST_ENABLE != 0)
/* Sends one 0x1FF voltage frame with a single slot driven and the rest at 0 V. */
static void MotorIdTest_SendSlot(uint8_t slot, int16_t voltage)
{
  uint8_t p[8] = { 0U };

  p[slot * 2U]      = (uint8_t)(((uint32_t)(int32_t)voltage >> 8) & 0xFFU);
  p[slot * 2U + 1U] = (uint8_t)((uint32_t)(int32_t)voltage & 0xFFU);

  (void)BSP_CAN2_Send(0x1FFU, p, 8U, 0U);
}

/* Sends one frame with every slot at 0 V, the defined idle state for a GM6020. */
static void MotorIdTest_SendIdle(void)
{
  uint8_t z[8] = { 0U };

  (void)BSP_CAN2_Send(0x1FFU, z, 8U, 0U);
}

/**
  * @brief  Energises each 0x1FF byte pair in turn and records what reacted.
  * @note   Voltage and duration are deliberately tiny: the point is to observe
  *         which motor answers, not to move the mechanism. Any motor that
  *         does not answer is left untouched because only one slot is
  *         non-zero at a time.
  */
void MotorIdTestTask(void *argument)
{
  uint16_t start_ang[MOTOR_NUM];
  int16_t  peak[MOTOR_NUM];
  uint8_t  slot;
  uint8_t  i;
  uint32_t t0;

  (void)argument;

  osDelay(2000U);

  for (slot = 0U; slot < 4U; slot++)
  {
    for (i = 0U; i < MOTOR_NUM; i++)
    {
      start_ang[i] = Motor_Get((motor_index_t)i)->angle_raw;
      peak[i] = 0;
    }

    t0 = osKernelGetTickCount();
    while ((osKernelGetTickCount() - t0) < MOTOR_ID_TEST_ON_MS)
    {
      MotorIdTest_SendSlot(slot, MOTOR_ID_TEST_LEVEL);

      for (i = 0U; i < MOTOR_NUM; i++)
      {
        int16_t c = Motor_Get((motor_index_t)i)->current_raw;
        if (c < 0)
        {
          c = (int16_t)(-c);
        }
        if (c > peak[i])
        {
          peak[i] = c;
        }
      }
      osDelay(5U);
    }

    /* Full idle gap: lets the motor coast to rest before the next slot, so a
       residual current cannot be mistaken for the next slot's response. */
    t0 = osKernelGetTickCount();
    while ((osKernelGetTickCount() - t0) < MOTOR_ID_TEST_OFF_MS)
    {
      MotorIdTest_SendIdle();
      osDelay(10U);
    }

    for (i = 0U; i < MOTOR_NUM; i++)
    {
      int16_t d = (int16_t)(Motor_Get((motor_index_t)i)->angle_raw - start_ang[i]);

      if (d > 4096)
      {
        d = (int16_t)(d - 8192);
      }
      else if (d < -4096)
      {
        d = (int16_t)(d + 8192);
      }

      can2_slot_peak[slot][i] = peak[i];
      can2_slot_delta[slot][i] = d;
    }
  }

  can2_slot_done = 1U;

  for (;;)
  {
    MotorIdTest_SendIdle();
    osDelay(10U);
  }
}
#endif /* MOTOR_ID_TEST_ENABLE */
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
