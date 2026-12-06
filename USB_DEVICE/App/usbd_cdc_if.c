/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v1.0_Cube
  * @brief          : Usb device for Virtual Com Port.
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
#include "usbd_cdc_if.h"

/* USER CODE BEGIN INCLUDE */
#include <stdio.h>
#include <string.h>
#include "chassis_link.h"
#include "imu_serial.h"
#include "vision_config.h"
#include "vision_link.h"

/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device library.
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_Private_Variables
  * @brief Private variables.
  * @{
  */

/* Create buffer for reception and transmission           */
/* It's up to user to redefine and/or remove those define */
/** Received data over USB are stored in this buffer      */
uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */
#if VISION_USB_PROTOCOL_ENABLE
static uint8_t s_line_coding[7] = {0x00U, 0x10U, 0x0EU, 0x00U, 0U, 0U, 8U}; /* 921600 8N1 */
#else
static uint8_t s_line_coding[7] = {0x00U, 0xC2U, 0x01U, 0U, 0U, 0U, 8U};   /* 115200 8N1 */

/* Keep the OUT packet until its replies have completed on the IN endpoint. */
static uint32_t s_rx_length;
static uint32_t s_rx_offset;
static uint8_t s_line[sizeof("STATUS")];  /* Longest request plus optional CR. */
static uint8_t s_line_length;
static uint8_t s_line_overflow;
#endif

/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceHS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_HS(void);
static int8_t CDC_DeInit_HS(void);
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_HS(uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_HS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */
#if !VISION_USB_PROTOCOL_ENABLE
static void Cdc_ProcessRx(void);
#endif

/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_CDC_ItfTypeDef USBD_Interface_fops_HS =
{
  CDC_Init_HS,
  CDC_DeInit_HS,
  CDC_Control_HS,
  CDC_Receive_HS,
  CDC_TransmitCplt_HS
};

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Initializes the CDC media low layer over the USB HS IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_HS(void)
{
  /* USER CODE BEGIN 8 */
#if !VISION_USB_PROTOCOL_ENABLE
  s_rx_length = 0U;
  s_rx_offset = 0U;
  s_line_length = 0U;
  s_line_overflow = 0U;
#endif

  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, UserTxBufferHS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
  return (USBD_OK);
  /* USER CODE END 8 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @param  None
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_HS(void)
{
  /* USER CODE BEGIN 9 */
#if VISION_USB_PROTOCOL_ENABLE
  VisionLink_InvalidateCommand();
#endif
  return (USBD_OK);
  /* USER CODE END 9 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 10 */
  switch(cmd)
  {
  case CDC_SEND_ENCAPSULATED_COMMAND:

    break;

  case CDC_GET_ENCAPSULATED_RESPONSE:

    break;

  case CDC_SET_COMM_FEATURE:

    break;

  case CDC_GET_COMM_FEATURE:

    break;

  case CDC_CLEAR_COMM_FEATURE:

    break;

  /*******************************************************************************/
  /* Line Coding Structure                                                       */
  /*-----------------------------------------------------------------------------*/
  /* Offset | Field       | Size | Value  | Description                          */
  /* 0      | dwDTERate   |   4  | Number |Data terminal rate, in bits per second*/
  /* 4      | bCharFormat |   1  | Number | Stop bits                            */
  /*                                        0 - 1 Stop bit                       */
  /*                                        1 - 1.5 Stop bits                    */
  /*                                        2 - 2 Stop bits                      */
  /* 5      | bParityType |  1   | Number | Parity                               */
  /*                                        0 - None                             */
  /*                                        1 - Odd                              */
  /*                                        2 - Even                             */
  /*                                        3 - Mark                             */
  /*                                        4 - Space                            */
  /* 6      | bDataBits  |   1   | Number Data bits (5, 6, 7, 8 or 16).          */
  /*******************************************************************************/
  case CDC_SET_LINE_CODING:
    if (length == sizeof(s_line_coding))
    {
      memcpy(s_line_coding, pbuf, sizeof(s_line_coding));
    }
    break;

  case CDC_GET_LINE_CODING:
    if (length == sizeof(s_line_coding))
    {
      memcpy(pbuf, s_line_coding, sizeof(s_line_coding));
    }
    break;

  case CDC_SET_CONTROL_LINE_STATE:

    break;

  case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 10 */
}

/**
  * @brief Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAILL
  */
static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 11 */
#if VISION_USB_PROTOCOL_ENABLE
  VisionLink_FeedRx(Buf, *Len, HAL_GetTick());
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
  (void)USBD_CDC_ReceivePacket(&hUsbDeviceHS);
#else
  UNUSED(Buf);  /* The configured RX buffer is always UserRxBufferHS. */
  s_rx_length = *Len;
  s_rx_offset = 0U;
  Cdc_ProcessRx();
#endif
  return (USBD_OK);
  /* USER CODE END 11 */
}

/**
  * @brief  Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_HS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 12 */
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceHS.pClassData;
  if ((hcdc == NULL) || (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED))
  {
    return USBD_FAIL;
  }
  if (hcdc->TxState != 0U)
  {
    return USBD_BUSY;
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, Buf, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceHS);
  /* USER CODE END 12 */
  return result;
}

/**
  * @brief  CDC_TransmitCplt_HS
  *         Data transmitted callback
  *
  *         @note
  *         This function is IN transfer complete callback used to inform user that
  *         the submitted Data is successfully sent over USB.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_TransmitCplt_HS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 14 */
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
#if !VISION_USB_PROTOCOL_ENABLE
  Cdc_ProcessRx();
#endif
  /* USER CODE END 14 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */
#if !VISION_USB_PROTOCOL_ENABLE
static uint8_t Cdc_ReplyToImu(void)
{
  ImuSerialSample_t sample;
  uint32_t age;
  int length;

  ImuSerial_GetSample(&sample);
  age = HAL_GetTick() - sample.last_rx_ms;
  length = snprintf((char *)UserTxBufferHS, sizeof(UserTxBufferHS),
                    "IMU 1 %u %u %lu %lu %lu %lu %ld %ld %ld\n",
                    (unsigned)sample.ready, (unsigned)(sample.valid_frames != 0U && age < 100U),
                    (unsigned long)sample.rx_bytes, (unsigned long)sample.valid_frames,
                    (unsigned long)sample.rejected_frames, (unsigned long)sample.uart_errors,
                    (long)sample.roll_mdeg, (long)sample.pitch_mdeg, (long)sample.yaw_mdeg);
  if (length < 0 || (size_t)length >= sizeof(UserTxBufferHS))
  {
    return USBD_FAIL;
  }
  return CDC_Transmit_HS(UserTxBufferHS, (uint16_t)length);
}

static uint8_t Cdc_ReplyToYaw(void)
{
  ChassisYawFeedback_t yaw;
  int length;

  if (ChassisLink_GetYaw(&yaw) == 0U)
  {
    memcpy(UserTxBufferHS, "YAW 1 0\n", sizeof("YAW 1 0\n") - 1U);
    return CDC_Transmit_HS(UserTxBufferHS, sizeof("YAW 1 0\n") - 1U);
  }
  length = snprintf((char *)UserTxBufferHS, sizeof(UserTxBufferHS),
                    "YAW 1 1 %03X %u %u\n", (unsigned)yaw.feedback_id,
                    (unsigned)yaw.status, (unsigned)yaw.position_raw);
  if (length < 0 || (size_t)length >= sizeof(UserTxBufferHS))
  {
    return USBD_FAIL;
  }
  return CDC_Transmit_HS(UserTxBufferHS, (uint16_t)length);
}

static uint8_t Cdc_ReplyToRemote(void)
{
  ChassisRemote_t remote;
  int length;

  ChassisLink_GetRemote(&remote);
  length = snprintf((char *)UserTxBufferHS, sizeof(UserTxBufferHS),
                   "RC 1 %u %u %u %u %d %d %d %d %lu %lu\n",
                   (unsigned)((ChassisLink_GetReady() & CHASSIS_LINK_REMOTE_READY) != 0U),
                   (unsigned)remote.online, (unsigned)remote.switch_high,
                   (unsigned)remote.switch_low, (int)remote.channels[0],
                   (int)remote.channels[1], (int)remote.channels[2],
                   (int)remote.channels[3], (unsigned long)remote.frames,
                   (unsigned long)remote.rejected);
  if (length < 0 || (size_t)length >= sizeof(UserTxBufferHS))
  {
    return USBD_FAIL;
  }
  return CDC_Transmit_HS(UserTxBufferHS, (uint16_t)length);
}

static uint8_t Cdc_ReplyToCan1(void)
{
  static const char hex[] = "0123456789ABCDEF";
  static ChassisCanFrame_t nodes[CHASSIS_CAN_NODES];
  const uint8_t count = ChassisLink_GetCanNodes(nodes);
  const uint32_t now = HAL_GetTick();
  int length;
  uint8_t i;

  length = snprintf((char *)UserTxBufferHS, sizeof(UserTxBufferHS), "CAN1 1 %u %u",
                    (unsigned)((ChassisLink_GetReady() & CHASSIS_LINK_CAN_READY) != 0U),
                    (unsigned)ChassisLink_CanBusOff());
  if (length < 0 || (size_t)length >= sizeof(UserTxBufferHS))
  {
    return USBD_FAIL;
  }
  for (i = 0U; i < count; ++i)
  {
    const ChassisCanFrame_t *node = &nodes[i];
    const size_t space = sizeof(UserTxBufferHS) - (size_t)length;
    uint8_t byte;
    const int written = snprintf((char *)&UserTxBufferHS[length], space, " %03X:%lu:%lu:",
                                 (unsigned)node->id, (unsigned long)node->frames,
                                 (unsigned long)(now - node->last_tick));

    if (written < 0 || (size_t)written + 2U * node->len + 1U >= space)
    {
      return USBD_FAIL;
    }
    length += written;
    for (byte = 0U; byte < node->len; ++byte)
    {
      UserTxBufferHS[length++] = (uint8_t)hex[node->data[byte] >> 4U];
      UserTxBufferHS[length++] = (uint8_t)hex[node->data[byte] & 0x0FU];
    }
  }
  UserTxBufferHS[length++] = '\n';
  return CDC_Transmit_HS(UserTxBufferHS, (uint16_t)length);
}

static uint8_t Cdc_ReplyToLine(void)
{
  uint8_t length = s_line_length;

  if ((length != 0U) && (s_line[length - 1U] == '\r'))
  {
    length--;
  }

  if (s_line_overflow == 0U)
  {
    if (length == 0U)
    {
      return USBD_FAIL;  /* Empty lines only resynchronize the stream. */
    }
    if ((length == sizeof("PING") - 1U) && (memcmp(s_line, "PING", length) == 0))
    {
      memcpy(UserTxBufferHS, "PONG 1\n", sizeof("PONG 1\n") - 1U);
      return CDC_Transmit_HS(UserTxBufferHS, sizeof("PONG 1\n") - 1U);
    }
    if (length == sizeof("RC") - 1U && memcmp(s_line, "RC", length) == 0)
    {
      return Cdc_ReplyToRemote();
    }
    if (length == sizeof("CAN1") - 1U && memcmp(s_line, "CAN1", length) == 0)
    {
      return Cdc_ReplyToCan1();
    }
    if (length == sizeof("YAW") - 1U && memcmp(s_line, "YAW", length) == 0)
    {
      return Cdc_ReplyToYaw();
    }
    if (length == sizeof("IMU") - 1U && memcmp(s_line, "IMU", length) == 0)
    {
      return Cdc_ReplyToImu();
    }
    if ((length == sizeof("STATUS") - 1U) && (memcmp(s_line, "STATUS", length) == 0))
    {
      memcpy(UserTxBufferHS, "STATUS 1 00\n", sizeof("STATUS 1 00\n") - 1U);
      return CDC_Transmit_HS(UserTxBufferHS, sizeof("STATUS 1 00\n") - 1U);
    }
  }

  memcpy(UserTxBufferHS, "ERR\n", sizeof("ERR\n") - 1U);
  return CDC_Transmit_HS(UserTxBufferHS, sizeof("ERR\n") - 1U);
}

static void Cdc_ProcessRx(void)
{
  while (s_rx_offset < s_rx_length)
  {
    const uint8_t byte = UserRxBufferHS[s_rx_offset++];

    if (byte == '\n')
    {
      const uint8_t result = Cdc_ReplyToLine();
      s_line_length = 0U;
      s_line_overflow = 0U;

      if (result == USBD_OK)
      {
        return;  /* Resume from this offset in CDC_TransmitCplt_HS. */
      }
    }
    else if (s_line_length < sizeof(s_line))
    {
      s_line[s_line_length++] = byte;
    }
    else
    {
      s_line_overflow = 1U;
    }
  }

  /* The line may span multiple packets. Only the consumed packet is reused. */
  (void)USBD_CDC_ReceivePacket(&hUsbDeviceHS);
}
#endif /* !VISION_USB_PROTOCOL_ENABLE */

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */
