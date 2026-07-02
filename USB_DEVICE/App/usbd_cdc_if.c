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
#include "main.h"
#include <math.h>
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
#define   TIM6_CLK_HZ       72000000u

#define   CS1_LOW           HAL_GPIO_WritePin(SPI2_CS1_GPIO_Port, SPI2_CS1_Pin, GPIO_PIN_RESET)
#define   CS1_HIGH          HAL_GPIO_WritePin(SPI2_CS1_GPIO_Port, SPI2_CS1_Pin, GPIO_PIN_SET)
#define   CS2_LOW           HAL_GPIO_WritePin(SPI2_CS2_GPIO_Port, SPI2_CS2_Pin, GPIO_PIN_RESET)
#define   CS2_HIGH          HAL_GPIO_WritePin(SPI2_CS2_GPIO_Port, SPI2_CS2_Pin, GPIO_PIN_SET)

#define DAC_RANGE_MV        5000    // DAC输出范围
#define ADC_RANGE_MV        5120    // ADC输入范围

// ADC宏定义
#define ADC_RANGE_12288mV   0x0000
#define ADC_RANGE_10240mV   0x0001
#define ADC_RANGE_6144mV    0x0002
#define ADC_RANGE_5120mV    0x0003
#define ADC_RANGE_2560mV    0x0004
// ADC寄存器地址定义
#define DEVICE_ID_REG		    0x00		// 设备ID寄存器
#define RST_PWRCTL_REG		  0x04		// 复位和电源控制寄存器
#define SDI_CTL_REG			    0x08		// SDI数据输入控制寄存器
#define SDO_CTL_REG			    0x0C		// SDO数据输入控制寄存器
#define DATAOUT_CTL_REG		  0x10		// 数据输出控制寄存器
#define RANGE_SEL_REG		    0x14		// 输入范围选择控制寄存器
#define ALARM_REG			      0x20		// ALARM输出寄存器
#define ALARM_H_TH_REG		  0x24		// ALARM高阈值和滞后寄存器
#define ALARM_L_TH_REG		  0x28		// ALARM低阈值寄存器
// ADC芯片宏
#define   CS0_LOW           HAL_GPIO_WritePin(SPI1_CS0_GPIO_Port, SPI1_CS0_Pin, GPIO_PIN_RESET)
#define   CS0_HIGH          HAL_GPIO_WritePin(SPI1_CS0_GPIO_Port, SPI1_CS0_Pin, GPIO_PIN_SET)
#define   ADC_RST_LOW       HAL_GPIO_WritePin(ADC_RST_GPIO_Port, ADC_RST_Pin, GPIO_PIN_RESET)
#define   ADC_RST_HIGH      HAL_GPIO_WritePin(ADC_RST_GPIO_Port, ADC_RST_Pin, GPIO_PIN_SET)
#define   ADC_RVS           HAL_GPIO_ReadPin(ADC_RVS_GPIO_Port, ADC_RVS_Pin)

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
uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */
static USBCDC_Frame_t usbcdc_frame;
static volatile uint8_t usbcdc_frame_ready = 0;
static volatile uint8_t scan_process_pending = 0;
static uint8_t usbcdc_parser_state = 0;
static uint8_t usbcdc_payload_index = 0;

int16_t *scan_voltage_arr = NULL;
uint16_t scan_curr_row = 0;
uint16_t scan_curr_col = 0;
uint16_t scan_img_size = 512;

/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE BEGIN EXPORTED_VARIABLES */
extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;
extern TIM_HandleTypeDef htim6;

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_FS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */
static void USBCDC_ResetParser(void);
static void USBCDC_ProcessByte(uint8_t byte);
uint16_t Voltage_to_DAC(int16_t value_mV);
void SPI2_DAC_Write(uint16_t value, int channel);
int16_t ADC_to_Voltage(uint16_t adc_value);
uint16_t spi1_read_write_16bit(uint16_t txdata);
void SPI_ADC_Write_Reg(uint8_t addr, uint16_t data);
uint16_t SPI_ADC_Read_Reg(uint8_t addr);
uint16_t SPI_ADC_Read(void);
int16_t* Generate_Voltage_Array(int size, int16_t range);
void IMG_Scan_Process(void);
void TIM6_SetFrequency(uint16_t freq);

/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS,
  CDC_TransmitCplt_FS
};

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  Initializes the CDC media low layer over the FS USB IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_FS(void)
{
  /* USER CODE BEGIN 3 */
  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
  return (USBD_OK);
  /* USER CODE END 3 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_FS(void)
{
  /* USER CODE BEGIN 4 */
  return (USBD_OK);
  /* USER CODE END 4 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 5 */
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

    break;

    case CDC_GET_LINE_CODING:

    break;

    case CDC_SET_CONTROL_LINE_STATE:

    break;

    case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 5 */
}

/**
  * @brief  Data received over USB OUT endpoint are sent over CDC interface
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
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 6 */
  for (uint32_t i = 0; i < *Len; ++i)
  {
    USBCDC_ProcessByte(Buf[i]);
  }

  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
  return (USBD_OK);
  /* USER CODE END 6 */
}

/**
  * @brief  CDC_Transmit_FS
  *         Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  *         @note
  *
  *
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 7 */
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
  if (hcdc->TxState != 0){
    return USBD_BUSY;
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, Buf, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
  /* USER CODE END 7 */
  return result;
}

/**
  * @brief  CDC_TransmitCplt_FS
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
static int8_t CDC_TransmitCplt_FS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 13 */
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  /* USER CODE END 13 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */
static void USBCDC_ResetParser(void)
{
  usbcdc_parser_state = 0;
  usbcdc_payload_index = 0;
}

static void USBCDC_ProcessByte(uint8_t byte)
{
  switch (usbcdc_parser_state)
  {
    case 0:
      if (byte == USBCDC_FRAME_SOF)
      {
        memset(&usbcdc_frame, 0, sizeof(usbcdc_frame));
        usbcdc_parser_state = 1;
      }
      break;

    case 1:
      usbcdc_frame.cmd = byte;
      usbcdc_parser_state = 2;
      break;

    case 2:
      usbcdc_frame.len = byte;
      if (usbcdc_frame.len > USBCDC_MAX_PAYLOAD)
      {
        USBCDC_ResetParser();
      }
      else if (usbcdc_frame.len == 0u)
      {
        usbcdc_frame_ready = 1;
        USBCDC_ResetParser();
      }
      else
      {
        usbcdc_payload_index = 0;
        usbcdc_parser_state = 3;
      }
      break;

    case 3:
      usbcdc_frame.payload[usbcdc_payload_index++] = byte;
      if (usbcdc_payload_index >= usbcdc_frame.len)
      {
        usbcdc_frame_ready = 1;
        USBCDC_ResetParser();
      }
      break;

    default:
      USBCDC_ResetParser();
      break;
  }
}

void USBCDC_Service(void)
{
  if (scan_process_pending)
  {
    scan_process_pending = 0;
    IMG_Scan_Process();
  }

  if (!usbcdc_frame_ready)
  {
    return;
  }

  usbcdc_frame_ready = 0;

  switch (usbcdc_frame.cmd)
  {
    case USBCDC_CMD_PING:
      USBCDC_SendFrame(USBCDC_CMD_PING, (const uint8_t *)"OK", 2);
      break;

    case USBCDC_CMD_LED_SET:
      if (usbcdc_frame.len > 0u)
      {
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin,
                          (usbcdc_frame.payload[0] != 0u) ? GPIO_PIN_RESET : GPIO_PIN_SET);
      }
      USBCDC_SendFrame(USBCDC_CMD_STATUS, (const uint8_t *)"LED", 3);
      break;

    case USBCDC_CMD_ECHO:
      USBCDC_SendFrame(USBCDC_CMD_ECHO, usbcdc_frame.payload, usbcdc_frame.len);
      break;

    case USBCDC_CMD_STATUS:
    {
      uint8_t status_payload[2] = {1u, (uint8_t)HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin)};
      USBCDC_SendFrame(USBCDC_CMD_STATUS, status_payload, sizeof(status_payload));
      break;
    }
    case USBCDC_DAC_SET:
    {
      uint8_t channel_index = usbcdc_frame.payload[0];
      int16_t mV_value = (int16_t)(usbcdc_frame.payload[1] << 8 | usbcdc_frame.payload[2]);
      uint16_t dac_value = Voltage_to_DAC(mV_value);
      SPI2_DAC_Write(dac_value, channel_index);
      USBCDC_SendFrame(USBCDC_DAC_SET, (const uint8_t *)usbcdc_frame.payload, 3);
      break;
    }
    case USBCDC_ADC_READ:
    {
      int8_t read_times = usbcdc_frame.payload[0];
      uint8_t adc_payload[2 * read_times];
      for (int8_t i = 0; i < read_times; ++i) {
        uint16_t adc_value = SPI_ADC_Read();
        int16_t mV_value = ADC_to_Voltage(adc_value);
        adc_payload[2 * i] = (uint8_t)(mV_value >> 8);
        adc_payload[2 * i + 1] = (uint8_t)(mV_value & 0xFF);
      }
      USBCDC_SendFrame(USBCDC_ADC_READ, adc_payload, sizeof(adc_payload));
      break;
    }
    case USBCDC_IMG_SCAN:
    {
      scan_img_size = usbcdc_frame.payload[0] << 8 | usbcdc_frame.payload[1];
      uint16_t img_voltage_range = usbcdc_frame.payload[2] << 8 | usbcdc_frame.payload[3];
      uint16_t img_scan_freq = usbcdc_frame.payload[4] << 8 | usbcdc_frame.payload[5];
      scan_voltage_arr = Generate_Voltage_Array(scan_img_size, img_voltage_range);
      scan_curr_row = 0;
      scan_curr_col = 0;
      TIM6_SetFrequency(img_scan_freq);
      HAL_TIM_Base_Start_IT(&htim6);
      break;
    }

    default:
      break;
  }
}

void IMG_Scan_Process(void) {
    if (scan_voltage_arr == NULL) {
        return;
    }
    if (scan_curr_row == scan_img_size) {
        HAL_TIM_Base_Stop_IT(&htim6);
        scan_process_pending = 0;
        free(scan_voltage_arr);
        scan_voltage_arr = NULL;
        return;
    }
    int16_t dac_col_mv = scan_voltage_arr[scan_curr_col];
    uint16_t dac_col_value = Voltage_to_DAC(dac_col_mv);
    SPI2_DAC_Write(dac_col_value, 0);
    int16_t dac_row_mv = scan_voltage_arr[scan_curr_row];
    uint16_t dac_row_value = Voltage_to_DAC(dac_row_mv);
    SPI2_DAC_Write(dac_row_value, 1);
    uint16_t adc_values[3];
    for (int i = 0; i < 3; i++) {
      adc_values[i] = SPI_ADC_Read();
    }
    int a = abs(adc_values[0] - adc_values[1]);
    int b = abs(adc_values[0] - adc_values[2]);
    int c = abs(adc_values[1] - adc_values[2]);
    uint16_t adc_value;
    if (a < b && a < c) {
      adc_value = (adc_values[0] + adc_values[1]) / 2;
    } else if (b < a && b < c) {
      adc_value = (adc_values[0] + adc_values[2]) / 2;
    } else {
      adc_value = (adc_values[1] + adc_values[2]) / 2;
    }
    uint8_t payload[6];
    payload[0] = (uint8_t)(scan_curr_row >> 8);
    payload[1] = (uint8_t)(scan_curr_row & 0xFF);
    payload[2] = (uint8_t)(scan_curr_col >> 8); 
    payload[3] = (uint8_t)(scan_curr_col & 0xFF);
    payload[4] = (uint8_t)(adc_value >> 8);
    payload[5] = (uint8_t)(adc_value & 0xFF);
    USBCDC_SendFrame(USBCDC_IMG_SCAN, (const uint8_t *)payload, sizeof(payload));
    if (scan_curr_row % 2 == 0) {
        // 偶数行：从左到右
        if (scan_curr_col < scan_img_size - 1) {
            scan_curr_col++;           // 正常右移
        } else {
            scan_curr_row++;           // 到达右边界，换行
            // scan_curr_col 保持不变（下一行从这里开始向左）
        }
    } else {
        // 奇数行：从右到左
        if (scan_curr_col > 0) {
            scan_curr_col--;           // 正常左移
        } else {
            scan_curr_row++;           // 到达左边界，换行
            // scan_curr_col 保持不变（下一行从这里开始向右）
        }
    }
}

uint8_t USBCDC_SendFrame(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  uint8_t frame[USBCDC_MAX_PAYLOAD + 3u];
  if (len > USBCDC_MAX_PAYLOAD)
  {
    return USBD_FAIL;
  }

  frame[0] = USBCDC_FRAME_SOF;
  frame[1] = cmd;
  frame[2] = len;
  if (len != 0u)
  {
    memcpy(&frame[3], payload, len);
  }

  return CDC_Transmit_FS(frame, (uint16_t)(3u + len));
}

uint16_t Voltage_to_DAC(int16_t value_mV) {
    double scaled = (value_mV + DAC_RANGE_MV) / (double)(DAC_RANGE_MV * 2);
    return (uint16_t)(scaled * 65535);
}

void SPI2_DAC_Write(uint16_t value, int channel) {
  if (channel == 0u) {
    CS1_LOW;
  } else if (channel == 1u) {
    CS2_LOW;
  }
  HAL_SPI_Transmit(&hspi2, (uint8_t*)&value, 1, 100);
  if (channel == 0u) {
    CS1_HIGH;
  } else if (channel == 1u) {
    CS2_HIGH;
  }
}

int16_t ADC_to_Voltage(uint16_t adc_value) {
  double scaled = (adc_value - 0x8000) / 32768.0;
  return (int16_t)(scaled * ADC_RANGE_MV);
}

uint16_t spi1_read_write_16bit(uint16_t txdata) {
    uint16_t rxdata;
    HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)&txdata, (uint8_t *)&rxdata, 1, 1000);
    return rxdata;
}

void SPI_ADC_Write_Reg(uint8_t addr, uint16_t data) {
  CS0_HIGH;
  while(!ADC_RVS);
  CS0_LOW;
  spi1_read_write_16bit((0xD0<<8) | addr);
	spi1_read_write_16bit(data);
  CS0_HIGH;
}

uint16_t SPI_ADC_Read_Reg(uint8_t addr) {
  uint16_t data;
  while(!ADC_RVS);
  CS0_LOW;
  spi1_read_write_16bit((0xC8<<8)|addr);
	spi1_read_write_16bit(0x0000);
  CS0_HIGH;

  while(!ADC_RVS);
  CS0_LOW;
	data = spi1_read_write_16bit(0x0000);
  CS0_HIGH;

  return data;
}

uint16_t SPI_ADC_Read(void) {
  uint16_t data;
  while (!ADC_RVS);
  CS0_LOW;
  data = spi1_read_write_16bit(0x0000);
  CS0_HIGH;
  return data;
}

void CM_ADC_Init(void) {
  ADC_RST_LOW;
  HAL_Delay(29);
  ADC_RST_HIGH;
  HAL_Delay(29);
  SPI_ADC_Write_Reg(RANGE_SEL_REG, 0x0003); //  选择±5.12V的量程
}

int16_t* Generate_Voltage_Array(int size, int16_t range) {
    if (size <= 0 || range < 0) {
        return NULL;
    }
    
    int16_t* arr = (int16_t*)malloc(size * sizeof(int16_t));
    if (arr == NULL) {
        return NULL;
    }
    
    // 等差数列：从 -range 到 +range，共 size 个点
    // 步长 = (终点 - 起点) / (size - 1)
    // 注意：当 size == 1 时，直接返回 0（中点）
    
    if (size == 1) {
        arr[0] = 0;
        return arr;
    }
    
    // 使用浮点计算步长，确保精度，最后转回 int16_t
    double step = (double)(2 * range) / (size - 1);
    
    for (int i = 0; i < size; i++) {
        double val = -range + step * i;      // 线性插值
        arr[i] = (int16_t)round(val);         // 四舍五入取整
    }
    
    return arr;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        scan_process_pending = 1;
    }
}

void TIM6_SetFrequency(uint16_t freq)
{
    if (freq == 0) freq = 1000;     // 默认 1000Hz
    
    // 固定预分频：72MHz → 1MHz (PSC = 72)
    // ARR 直接对应微秒级，便于计算
    uint16_t psc = (uint16_t)((TIM6_CLK_HZ / 1000000u) - 1);  // PSC = 72
    uint16_t arr = (uint16_t)((1000000u / freq) - 1);         // ARR = (1MHz / freq) - 1
    
    // 关闭更新中断，防止参数切换时产生异常中断
    __HAL_TIM_DISABLE_IT(&htim6, TIM_IT_UPDATE);
    
    // 设置预分频和自动重装载值
    __HAL_TIM_SET_PRESCALER(&htim6, psc);
    __HAL_TIM_SET_AUTORELOAD(&htim6, arr);
    
    // 手动产生更新事件，使新参数立即生效并清零计数器
    htim6.Instance->EGR = TIM_EGR_UG;
    
    // 重新开启更新中断
    __HAL_TIM_ENABLE_IT(&htim6, TIM_IT_UPDATE);
}

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */
