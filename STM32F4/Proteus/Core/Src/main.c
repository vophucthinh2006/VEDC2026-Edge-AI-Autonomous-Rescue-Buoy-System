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
#include "adc.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* The same modules as the F407 firmware, compiled unchanged from ../App and ../Modules. */
#include "uart_protocol.h"
#include "confirm_button.h"
#include "st7735.h"
#include "ui_pages.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <reent.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Proteus has no BNO055 or INA226 model: two potentiometers on the ADC stand in for the heading
   (PA1) and the battery voltage (PA4). Guarded by dataMutex, like the F407's imu/control. */
typedef struct {
  float heading_deg, roll_deg, pitch_deg;
  uint8_t calib_sys, calib_mag;
  float volts;
  uint32_t last_read_ms;     /* 0 = never read */
  confirm_button_t confirm;  /* PE4, active low */
} sensors_t;
static sensors_t sensors;

/* FreeRTOS objects, created in MX_FREERTOS_Init (Core/Src/freertos.c). */
extern osMutexId_t dataMutexHandle;
extern osMessageQueueId_t uiQueueHandle;   /* uint8_t UI events, buttonTask -> uiTask */

#define SENSOR_PERIOD_MS     50U
#define TELEMETRY_PERIOD_MS  500U
#define SENSOR_TIMEOUT_MS    200U
#define UI_EVT_NEXT_PAGE     1U
#define UI_REFRESH_MS        250U
#define BUTTON_POLL_MS       10U
#define ADC_FULL_SCALE       4095.0f
#define BATTERY_EMPTY_V      9.0f    /* 3S LiPo, 3.0 V a cell */
#define BATTERY_FULL_V       12.6f   /* 4.2 V a cell */

static const st7735_t tft = {
  .spi = &hspi1,
  .cs_port = TFT_CS_GPIO_Port, .dc_port = TFT_DC_GPIO_Port, .rst_port = TFT_RST_GPIO_Port,
  .cs_pin = TFT_CS_Pin, .dc_pin = TFT_DC_Pin, .rst_pin = TFT_RST_Pin,
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* One polled conversion of channel, 0..4095; -1 when the ADC did not answer. */
static int32_t read_adc(uint32_t channel)
{
  ADC_ChannelConfTypeDef config = { .Channel = channel, .Rank = 1U, .SamplingTime = ADC_SAMPLETIME_84CYCLES };
  if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK || HAL_ADC_Start(&hadc1) != HAL_OK) return -1;
  int32_t raw = HAL_ADC_PollForConversion(&hadc1, 5U) == HAL_OK ? (int32_t)HAL_ADC_GetValue(&hadc1) : -1;
  (void)HAL_ADC_Stop(&hadc1);
  return raw;
}

/* shortcut: linear 9.0..12.6 V, not the F407's LiPo curve (Battery_CellPercent sits in battery.c with
   the INA226 driver, which needs I2C); fine for a potentiometer. */
static int battery_percent(float volts)
{
  float share = (volts - BATTERY_EMPTY_V) / (BATTERY_FULL_V - BATTERY_EMPTY_V);
  if (share < 0.0f) share = 0.0f;
  if (share > 1.0f) share = 1.0f;
  return (int)(share * 100.0f + 0.5f);
}

static bool sensors_fresh(uint32_t now)
{
  return sensors.last_read_ms != 0U && (uint32_t)(now - sensors.last_read_ms) <= SENSOR_TIMEOUT_MS;
}

/* Protocol_Send ends a line with '\n' only (what the Pi reads); Proteus' Virtual Terminal also
   needs '\r' to start the next line at column 0. */
static void new_terminal_line(void)
{
  (void)HAL_UART_Transmit(&huart2, (uint8_t *)"\r", 1U, 5U);
}

/* $IMU and $SYS in the F407's send_telemetry format (no $GPS: Proteus has no GPS model). Fields
   the simulation has no source for are fixed: not overturned, no motor fault, no E-stop, no Pi,
   disarmed, auto 1. */
static void send_telemetry(uint16_t sequence, const sensors_t *s, bool fresh)
{
  char imu[128], sys[128];
  vTaskSuspendAll();   /* %f is not task safe here, see float_format_lock */
  snprintf(imu, sizeof(imu), "%u,%.2f,%.2f,%.2f,%u,%u,%u", sequence, (double)s->pitch_deg, (double)s->roll_deg,
           (double)s->heading_deg, fresh ? 1U : 0U, 0U, (unsigned)s->calib_mag);
  snprintf(sys, sizeof(sys), "%u,%.2f,%u,%u,%u,%u,1,%u,%d", sequence, (double)s->volts, 0U, 0U, 0U, 0U,
           (unsigned)s->confirm.presses, battery_percent(s->volts));
  (void)xTaskResumeAll();
  Protocol_Send(&huart2, "IMU", imu);
  new_terminal_line();
  Protocol_Send(&huart2, "SYS", sys);
  new_terminal_line();
}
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
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* HAL's busy wait, but once the scheduler runs a blocking driver delay (ST7735 reset) sleeps the
   calling task instead of spinning: lower priority tasks keep running. Same as the F407. */
void HAL_Delay(uint32_t Delay)
{
  if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
  {
    vTaskDelay(pdMS_TO_TICKS(Delay) + 1U);   /* +1: at least Delay ms, as HAL promises */
    return;
  }
  uint32_t start = HAL_GetTick();
  uint32_t wait = Delay;
  if (wait < HAL_MAX_DELAY) wait += (uint32_t)uwTickFreq;
  while ((HAL_GetTick() - start) < wait) {}
}

/* float_format_lock: newlib's printf %f (_dtoa_r) keeps Bigints in reent state and mallocs them. With
   uiTask and telemetryTask formatting floats at once, the simulation hung after 4..8 s inside printf
   (a pad loop with a garbage width), configUSE_NEWLIB_REENTRANT notwithstanding. Both now format with
   the scheduler suspended (no hang in 60 s), and malloc is locked the same way. */
void __malloc_lock(struct _reent *r)
{
  (void)r;
  vTaskSuspendAll();
}

void __malloc_unlock(struct _reent *r)
{
  (void)r;
  (void)xTaskResumeAll();
}

/* vTaskDelayUntil without the burst of catch-up runs after a step overran. */
static void wait_next_period(TickType_t *wake, TickType_t period)
{
  if ((TickType_t)(xTaskGetTickCount() - *wake) >= period) *wake = xTaskGetTickCount();
  vTaskDelayUntil(wake, period);
}

/* 50 ms: the two potentiometers and the PE4 confirm button (the F407's controlTask reads the
   BNO055 and INA226 here). The ADC is read outside the mutex, only the store holds it. */
void StartSensorTask(void *argument)
{
  (void)argument;
  ConfirmButton_Init(&sensors.confirm, HAL_GetTick());
  TickType_t wake = xTaskGetTickCount();
  for (;;)
  {
    int32_t heading_raw = read_adc(ADC_CHANNEL_1);
    int32_t battery_raw = read_adc(ADC_CHANNEL_4);
    bool pressed = HAL_GPIO_ReadPin(CONFIRM_BTN_GPIO_Port, CONFIRM_BTN_Pin) == GPIO_PIN_RESET;

    osMutexAcquire(dataMutexHandle, osWaitForever);
    uint32_t now = HAL_GetTick();
    if (heading_raw >= 0 && battery_raw >= 0)
    {
      sensors.heading_deg = (float)heading_raw * 360.0f / ADC_FULL_SCALE;
      sensors.volts = BATTERY_EMPTY_V + (float)battery_raw * (BATTERY_FULL_V - BATTERY_EMPTY_V) / ADC_FULL_SCALE;
      sensors.roll_deg = 0.0f;
      sensors.pitch_deg = 0.0f;
      sensors.calib_sys = 3U;
      sensors.calib_mag = 3U;
      sensors.last_read_ms = now != 0U ? now : 1U;
    }
    ConfirmButton_Update(&sensors.confirm, pressed, now);
    osMutexRelease(dataMutexHandle);
    wait_next_period(&wake, pdMS_TO_TICKS(SENSOR_PERIOD_MS));
  }
}

/* 500 ms: $IMU/$SYS on USART2 (the Virtual Terminal), from a snapshot taken under the mutex. */
void StartTelemetryTask(void *argument)
{
  (void)argument;
  uint16_t sequence = 0U;
  TickType_t wake = xTaskGetTickCount();
  for (;;)
  {
    wait_next_period(&wake, pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    osMutexAcquire(dataMutexHandle, osWaitForever);
    sensors_t snap = sensors;
    bool fresh = sensors_fresh(HAL_GetTick());
    osMutexRelease(dataMutexHandle);
    send_telemetry(++sequence, &snap, fresh);
  }
}

/* 10 ms: debounces the USER button (PA0, active high) with the same module as the PE4 confirm
   button, and posts one UI event per press. Owns no shared data, so it needs no mutex. */
void StartButtonTask(void *argument)
{
  (void)argument;
  confirm_button_t button;
  ConfirmButton_Init(&button, HAL_GetTick());
  uint16_t presses_seen = 0U;
  for (;;)
  {
    ConfirmButton_Update(&button, HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin) == GPIO_PIN_SET, HAL_GetTick());
    if (button.presses != presses_seen)
    {
      presses_seen = button.presses;
      uint8_t event = UI_EVT_NEXT_PAGE;
      (void)osMessageQueuePut(uiQueueHandle, &event, 0U, 0U);   /* queue full: that press is dropped */
    }
    osDelay(BUTTON_POLL_MS);
  }
}

/* The TFT: waits for a button event (next page) or UI_REFRESH_MS, copies a snapshot under the mutex
   and draws it outside. Lowest priority, only it uses SPI1. Same as the F407's uiTask. */
void StartUiTask(void *argument)
{
  (void)argument;
  uint8_t page = UI_PAGE_IMU;
  bool clear = true;
  (void)ST7735_Init(&tft);
  for (;;)
  {
    uint8_t event;
    if (osMessageQueueGet(uiQueueHandle, &event, NULL, pdMS_TO_TICKS(UI_REFRESH_MS)) == osOK &&
        event == UI_EVT_NEXT_PAGE)
    {
      page = (uint8_t)((page + 1U) % UI_PAGE_COUNT);
      clear = true;
    }

    ui_snapshot_t snap;
    osMutexAcquire(dataMutexHandle, osWaitForever);
    uint32_t now = HAL_GetTick();
    snap.imu_valid = sensors_fresh(now);
    snap.heading_deg = sensors.heading_deg;
    snap.roll_deg = sensors.roll_deg;
    snap.pitch_deg = sensors.pitch_deg;
    snap.calib_sys = sensors.calib_sys;
    snap.calib_mag = sensors.calib_mag;
    snap.battery_ok = sensors.last_read_ms != 0U;
    snap.volts = sensors.volts;
    snap.amps = 0.0f;          /* no current sensor in the simulation */
    snap.mode = 'S';           /* disarmed: no motors here */
    snap.arm_block = 0U;
    snap.presses = sensors.confirm.presses;
    osMutexRelease(dataMutexHandle);
    snap.uptime_ms = now;
    snap.heap_free_bytes = (uint32_t)xPortGetFreeHeapSize();

    char lines[8][UI_LINE_CHARS + 1];
    /* float_format_lock: telemetryTask formats floats too */
    vTaskSuspendAll();
    size_t n = UiPages_Format(page, &snap, lines, 8U);
    (void)xTaskResumeAll();
    if (clear)
    {
      ST7735_FillRect(&tft, 0U, 0U, ST7735_WIDTH, ST7735_HEIGHT, ST7735_BLACK);
      clear = false;
    }
    for (size_t i = 0U; i < n; i++)
      ST7735_DrawString(&tft, 2U, (uint16_t)(4U + i * 14U), lines[i], i == 0U ? ST7735_YELLOW : ST7735_WHITE,
                        ST7735_BLACK, 1U);
  }
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM11 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM11)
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
