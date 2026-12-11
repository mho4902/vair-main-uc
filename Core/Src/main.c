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
#include <stdbool.h>

#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stddef.h>

#include "drive_mode.h"
#include "vesc_can.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* VESC CAN id of this node: must not collide with a VESC (or VESC id+1) or the BMS (104) */
#define CAN_NODE_ID             106U
/* Standard 11-bit id for the button counter (LispBM test script: event-can-sid) */
#define CAN_LISP_TEST_SID       0x123U
/* VESC ids on the bus (VESC Tool: App Settings -> General -> VESC ID) */
#define VESC_ESC_ID             104U
#define VESC_BMS_ID             3U
/* How long to wait for a reply from the ESC */
#define REPLY_TIMEOUT_MS        100U
/* Ignore button edges closer together than this (contact bounce) */
#define BUTTON_DEBOUNCE_MS      50U
/* Periodic status line on the console */
#define STATUS_PRINT_PERIOD_MS  10000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;
__IO uint32_t BspButtonState = BUTTON_RELEASED;

FDCAN_HandleTypeDef hfdcan1;

/* USER CODE BEGIN PV */
static uint32_t buttonCounter = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
/* USER CODE BEGIN PFP */
static bool WaitNodeTick(uint8_t id, size_t tickOffset, uint32_t since);
static void PrintDriveStatus(const char *tag, bool sinceLastPress);
static void ShowModeOnLeds(void);
static void PrintEsc(void);
static void PrintBms(void);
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
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */
  /* Filters, RX interrupts and start of FDCAN1 */
  if (!vesc_can_init(&hfdcan1, CAN_NODE_ID))
  {
    Error_Handler();
  }
  /* Standard-id frames (drive mode command) go to the drive mode module */
  vesc_can_set_sid_handler(drive_mode_on_sid);
  drive_mode_init(VESC_ESC_ID);
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);
  BSP_LED_Init(LED_BLUE);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN BSP */

  /* -- Sample board code to send message over COM1 port ---- */
  printf("Welcome to STM32 world !\r\n");
  printf("VESC CAN node id %lu, 500 kbit/s, ESC %u\r\n", (unsigned long)CAN_NODE_ID, VESC_ESC_ID);
  printf("Drive mode REGULAR/GLIDE: button or CAN 0x%03X (B0 0=regular 1=glide 2=toggle),\r\n"
         "  only at standstill with throttle released. Status on CAN 0x%03X every %u ms.\r\n"
         "  LED green = REGULAR, blue = GLIDE. Speed limit %u.%u km/h.\r\n",
         (unsigned)DRIVE_CAN_SID_CMD, (unsigned)DRIVE_CAN_SID_STATUS, (unsigned)DRIVE_STATUS_PERIOD_MS,
         (unsigned)(DRIVE_SPEED_LIMIT_KMH_X10 / 10), (unsigned)(DRIVE_SPEED_LIMIT_KMH_X10 % 10));

  /* -- LEDs show the drive mode ---- */
  ShowModeOnLeds();

  /* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t lastPressTick = 0;
  uint32_t lastStatusPrintTick = HAL_GetTick();

  while (1)
  {

    /* -- User push-button in interrupt mode ---- */
    if (BspButtonState == BUTTON_PRESSED)
    {
      /* Update button state */
      BspButtonState = BUTTON_RELEASED;

      if ((HAL_GetTick() - lastPressTick) >= BUTTON_DEBOUNCE_MS)
      {
        lastPressTick = HAL_GetTick();
        buttonCounter++;
        printf("--- button %lu\r\n", (unsigned long)buttonCounter);

        /* ---- Toggle the drive mode (refused unless standing still, throttle released) ---- */
        (void)drive_mode_request(DRIVE_REQ_TOGGLE, "button");

        /* ---- Example WRITE: counter as standard frame for the LispBM script ---- */
        uint8_t counterData[4] = {
          (uint8_t)(buttonCounter >> 24), (uint8_t)(buttonCounter >> 16),
          (uint8_t)(buttonCounter >> 8),  (uint8_t)buttonCounter
        };
        if (!vesc_can_send_sid(CAN_LISP_TEST_SID, counterData, sizeof(counterData)))
        {
          printf("TX counter failed\r\n");
        }

        /* ---- Example READ ----
           The fault code is not part of the CAN status broadcasts, so ask the ESC
           for it (plus tachometer, currents, ...) and wait briefly for the reply. */
        uint32_t requestTick = HAL_GetTick();
        if (vesc_can_request_values(VESC_ESC_ID))
        {
          (void)WaitNodeTick(VESC_ESC_ID, offsetof(vesc_can_node_t, values_tick), requestTick);
        }

        PrintDriveStatus("button", true);
        drive_mode_mark_max();
        PrintEsc();
        PrintBms();
        vesc_can_print_bus_errors();
      }
    }

    /* Listen every cycle: decode received frames silently into the node table */
    vesc_can_process();
    /* Drive mode: glide limit, VESC limit writes, status frame */
    drive_mode_task();
    ShowModeOnLeds();

    if ((HAL_GetTick() - lastStatusPrintTick) >= STATUS_PRINT_PERIOD_MS)
    {
      lastStatusPrintTick = HAL_GetTick();
      PrintDriveStatus("status", false);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_0);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV4;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 1;
  hfdcan1.Init.NominalSyncJumpWidth = 6;
  hfdcan1.Init.NominalTimeSeg1 = 17;
  hfdcan1.Init.NominalTimeSeg2 = 6;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 0;
  hfdcan1.Init.ExtFiltersNbr = 1;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */
  /* 12 MHz / 1 = 12 MHz tq; 1 + 17 + 6 = 24 tq -> 500 kbit/s, sample point 75 %.
     SJW 6 tolerates ~0.98 % clock deviation (HSI RC oscillator vs. VESC crystal);
     the old 20/3/SJW3 setting tolerated only ~0.49 %.
     Filters, interrupts and HAL_FDCAN_Start() are done in vesc_can_init(). */
  /* USER CODE END FDCAN1_Init 2 */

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CAN_STBY_GPIO_Port, CAN_STBY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : CAN_STBY_Pin */
  GPIO_InitStruct.Pin = CAN_STBY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CAN_STBY_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* Print a scaled integer value, e.g. PrintScaled(-153, 10) -> "-15.3" */
static void PrintScaled(int32_t v, int32_t scale)
{
  uint32_t a = (v < 0) ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
  printf("%s%lu.%0*lu", (v < 0) ? "-" : "", (unsigned long)(a / (uint32_t)scale),
         (scale >= 1000) ? 3 : ((scale >= 100) ? 2 : 1), (unsigned long)(a % (uint32_t)scale));
}

/**
  * @brief  Keep decoding until the given *_tick field of node `id` is updated at or
  *         after `since`, or REPLY_TIMEOUT_MS passes.
  * @param  tickOffset offsetof(vesc_can_node_t, <tick field>)
  */
static bool WaitNodeTick(uint8_t id, size_t tickOffset, uint32_t since)
{
  while ((HAL_GetTick() - since) < REPLY_TIMEOUT_MS)
  {
    vesc_can_process();
    const vesc_can_node_t *n = vesc_can_get_node(id);
    if (n != NULL)
    {
      uint32_t tick = *(const uint32_t *)((const uint8_t *)n + tickOffset);
      if ((tick != 0U) && ((tick - since) < 0x80000000UL))
      {
        return true;
      }
    }
  }
  return false;
}

/* Print km/h*10 as "12.3 km/h", or "? km/h" while the VESC setup info is unknown */
static void PrintKmh(int32_t kmh_x10, bool known)
{
  if (known)
  {
    PrintScaled(kmh_x10, 10);
    printf(" km/h");
  }
  else
  {
    printf("? km/h");
  }
}

/**
  * @brief  Print the drive state: mode, speed, limit, throttle/brake ADC voltages
  *         from the VESC (STATUS_6) and the highest speed.
  * @param  sinceLastPress also print the highest speed since the last button press
  */
static void PrintDriveStatus(const char *tag, bool sinceLastPress)
{
  drive_info_t d;
  drive_mode_get_info(&d);

  printf("[%s] mode=%s speed=", tag, drive_mode_name(d.mode));
  PrintKmh(d.speed_kmh_x10, d.speed_limit_ok);
  printf(" (%ld erpm) limit=", (long)d.erpm);
  PrintKmh(d.limit_kmh_x10, d.speed_limit_ok);
  if (d.mode == DRIVE_MODE_GLIDE)
  {
    printf(" hold=");
    PrintKmh(d.glide_kmh_x10, d.speed_limit_ok);
    printf(" (drives from %u.%u)", (unsigned)(GLIDE_MIN_KMH_X10 / 10), (unsigned)(GLIDE_MIN_KMH_X10 % 10));
  }
  printf(" drive=%s vesc=%s esc=", d.drive_enabled ? "on" : "OFF",
         d.vesc_acked ? "acked" : (d.conf_read ? "PENDING" : "NO-CONF"));
  if (d.esc_fresh)
  {
    printf("ok\r\n");
  }
  else if (d.esc_age_ms == UINT32_MAX)
  {
    printf("NO DATA (STATUS + STATUS_6 broadcasts enabled?)\r\n");
  }
  else
  {
    printf("STALE %lums\r\n", (unsigned long)d.esc_age_ms);
  }

  printf("        throttle ADC1=");
  PrintScaled(d.throttle_mV, 1000);
  printf("V %u%%%s, brake ADC2=", d.throttle_pct, d.throttle_full ? " FULL" : "");
  PrintScaled(d.brake_mV, 1000);
  printf("V %s, max speed ", d.braking ? "ON" : "off");
  PrintKmh(d.max_kmh_x10, d.speed_limit_ok);
  printf(" (%ld erpm) since boot", (long)d.max_erpm);
  if (sinceLastPress)
  {
    printf(", ");
    PrintKmh(d.max_mark_kmh_x10, d.speed_limit_ok);
    printf(" since last press");
  }
  printf("\r\n");
}

/* Green = REGULAR, blue = GLIDE */
static void ShowModeOnLeds(void)
{
  static int shown = -1;
  drive_mode_t mode = drive_mode_get();

  if ((int)mode == shown)
  {
    return;
  }
  shown = (int)mode;
  if (mode == DRIVE_MODE_GLIDE)
  {
    BSP_LED_Off(LED_GREEN);
    BSP_LED_On(LED_BLUE);
  }
  else
  {
    BSP_LED_On(LED_GREEN);
    BSP_LED_Off(LED_BLUE);
  }
}

/**
  * @brief  Print the ESC values: fault, tachometer, currents, voltage.
  */
static void PrintEsc(void)
{
  const vesc_can_node_t *n = vesc_can_get_node(VESC_ESC_ID);
  uint32_t now = HAL_GetTick();

  if ((n == NULL) || ((n->values_tick == 0U) && (n->status_tick == 0U)))
  {
    printf("ESC %u: no data (no reply to values request, no status frames)\r\n", VESC_ESC_ID);
    return;
  }

  printf("ESC %u: fault=", VESC_ESC_ID);
  if (n->values_tick != 0U)
  {
    printf("%s (%u), %lums ago\r\n", vesc_can_fault_name(n->fault_code), n->fault_code,
           (unsigned long)(now - n->values_tick));
  }
  else
  {
    printf("unknown (no reply)\r\n");
  }

  printf("        tacho=%ld erpm=%ld I_motor=", (long)n->tachometer, (long)n->erpm);
  PrintScaled(n->current_x10, 10);
  printf("A I_in=");
  PrintScaled(n->current_in_x10, 10);
  printf("A duty=");
  PrintScaled(n->duty_x1000, 1000);
  printf(" Vin=");
  PrintScaled(n->v_in_x10, 10);
  printf("V Tfet=");
  PrintScaled(n->temp_fet_x10, 10);
  printf("C\r\n");
}

/**
  * @brief  Print the BMS state of charge (from its SOC_SOH_TEMP_STAT broadcast).
  */
static void PrintBms(void)
{
  const vesc_can_node_t *n = vesc_can_get_node(VESC_BMS_ID);

  if ((n == NULL) || (n->bms_tick == 0U))
  {
    printf("BMS %u: no data (no SOC broadcast received)\r\n", VESC_BMS_ID);
    return;
  }

  /* SoC/SoH are 0..255 on the wire -> percent * 10 */
  printf("BMS %u: SoC=", VESC_BMS_ID);
  PrintScaled((int32_t)((n->bms_soc * 1000U + 127U) / 255U), 10);
  printf("%% SoH=");
  PrintScaled((int32_t)((n->bms_soh * 1000U + 127U) / 255U), 10);
  printf("%% cell min/max=");
  PrintScaled(n->bms_v_cell_min_mV, 1000);
  printf("/");
  PrintScaled(n->bms_v_cell_max_mV, 1000);
  printf("V Tcell_max=%dC%s%s, %lums ago\r\n", n->bms_t_cell_max,
         (n->bms_flags & 0x01U) ? " charging" : "",
         (n->bms_flags & 0x02U) ? " balancing" : "",
         (unsigned long)(HAL_GetTick() - n->bms_tick));
}

/* USER CODE END 4 */

/**
  * @brief  BSP Push Button callback
  * @param  Button Specifies the pressed button
  * @retval None
  */
void BSP_PB_Callback(Button_TypeDef Button)
{
  if (Button == BUTTON_USER)
  {
    BspButtonState = BUTTON_PRESSED;
  }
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
