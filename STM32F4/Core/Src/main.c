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
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "actuators.h"
#include "battery.h"
#include "buzzer.h"
#include "lights.h"
#include "app_config.h"
#include "control.h"
#include "gps_nmea.h"
#include "imu.h"
#include "imu_watchdog.h"
#include "i2c_bus.h"
#include "hw_test.h"
#include "lora_beacon.h"
#include "uart_protocol.h"
#include "confirm_button.h"
#include "st7735.h"
#include "ui_pages.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BNO055_READ_PERIOD_MS  10U   /* fusion output data rate 100 Hz (Table 3-14) */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t pi_rx_byte, gps_rx_byte;
static pi_command_t pi_command;
static gps_state_t gps;
static bno055_euler_t imu;
static controller_t control;
imu_watchdog_t imu_watchdog;   /* not static: read live over ST-LINK */

/* FreeRTOS objects, created in MX_FREERTOS_Init (Core/Src/freertos.c). dataMutex guards everything
   the superloop used to own alone (imu, control, gps, pi_command, UART4 TX, the LoRa state):
   control, LoRa and telemetry hold it for their whole step, the UI only to copy a snapshot. */
extern osMutexId_t dataMutexHandle;
extern osMessageQueueId_t uiQueueHandle;   /* uint8_t UI events, buttonTask -> uiTask */

#define UI_EVT_NEXT_PAGE  1U
#define UI_REFRESH_MS     250U
#define BUTTON_POLL_MS    10U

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
#if !PI_LINK_TEST_ENABLED
static void send_telemetry(uint16_t sequence)
{
  char payload[128];
  uint32_t now = HAL_GetTick();
  /* Same freshness rule as Control_Tick: a good read within IMU_TIMEOUT_MS. Not imu.valid, which a
     single failed I2C read clears for one tick: the Pi stopped the boat on it (safety.py imu_stale)
     and the front motor braked, while the F407 itself stayed armed. */
  bool imu_ok = control.last_imu_ms != 0U && (uint32_t)(now - control.last_imu_ms) <= IMU_TIMEOUT_MS;

  snprintf(payload, sizeof(payload), "%u,%.2f,%.2f,%.2f,%u,%u,%u", sequence, imu.pitch_deg, imu.roll_deg, imu.heading_deg, imu_ok ? 1U : 0U, control.overturned ? 1U : 0U, (unsigned)imu.mag_calibration);
  Protocol_Send(&huart4, "IMU", payload);
  snprintf(payload, sizeof(payload), "%u,%.6f,%.6f,%u,%.1f,%.2f,%.1f", sequence, gps.latitude_deg, gps.longitude_deg, gps.fix, gps.hdop, gps.speed_mps, gps.course_deg);
  Protocol_Send(&huart4, "GPS", payload);
  /* armed and auto let the Pi sweep its camera while the boat waits; with no RC transmitter auto is
     always 1. Then the presses of the victim's confirm button (PE4) since boot, and the battery's
     charge in % (-1 unknown) after its voltage in the first field. */
  snprintf(payload, sizeof(payload), "%u,%.2f,%u,%u,%u,%u,1,%u,%d", sequence, (double)Battery_Volts(), control.motor_fault ? 1U : 0U,
           control.estop ? 1U : 0U, pi_command.pi_link_ok ? 1U : 0U, control.armed ? 1U : 0U, (unsigned)control.confirm.presses,
           Battery_Percent());
  Protocol_Send(&huart4, "SYS", payload);
}
#endif

#if !HW_TEST_ENABLED
/* Events for the shore station over LoRa: a person the Pi reported, the boat overturned (again
   every TILT_REPEAT_MS while it stays so), the confirm button pressed. */
static void report_events(uint32_t now)
{
  static bool was_overturned;
  static uint32_t last_tilt_ms;
  static uint16_t presses_seen;
  if (control.overturned && (!was_overturned || (uint32_t)(now - last_tilt_ms) >= TILT_REPEAT_MS))
  {
    LoraBeacon_ReportTilt(imu.roll_deg, imu.pitch_deg, now);
    last_tilt_ms = now;
  }
  was_overturned = control.overturned;
  if (control.confirm.presses != presses_seen)
  {
    presses_seen = control.confirm.presses;
    LoraBeacon_ReportConfirm(presses_seen, now);
  }
}
#endif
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
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_I2C3_Init();
  MX_SPI2_Init();
  MX_USART3_UART_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM8_Init();
  MX_UART4_Init();
  MX_SPI1_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  Protocol_Init(&pi_command);
  GPS_Init(&gps);
  Control_Init(&control);
  Lights_Init();           /* off until the shore station sends the admin's command */
  LoraBeacon_Init(&hspi2, &gps, &imu, &control); /* SPI2 + NSS PB12 + RST PC4, non-blocking */
#if HW_TEST_ENABLED
  HwTest_Init();
#else
  Actuators_Init();
  Actuators_StartEscs();   /* stop signal from boot so the ESCs arm */
  Buzzer_Init();
  Buzzer_Beep(1U);         /* firmware is up */
#endif
  ImuWatchdog_Init(&imu_watchdog, IMU_Init(), HAL_GetTick());   /* a failed init is tried again */
  Battery_Init(&hi2c1);    /* INA226 remains on I2C1 (PB8/PB9); BNO055 uses I2C3. */

  HAL_UART_Receive_IT(&huart4, &pi_rx_byte, 1U);
  HAL_UART_Receive_IT(&huart3, &gps_rx_byte, 1U);
  /* USART2 (PA2, half duplex) was the FS-iA6B's iBUS: there is no RC transmitter any more, nothing
     reads it. CubeMX still sets it up; remove it in STM32F4.ioc to free the pin. */

  /* With FreeRTOS on, CubeMX 6.18 stopped emitting these three enables in MX_GPIO_Init though the
     .ioc still enables the lines (LoRa DIO0..2, BNO055 INT, PE4). Their handlers call no RTOS API. */
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  /* The superloop is now five tasks (USER CODE 4), started by osKernelStart below. */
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  uint32_t now = HAL_GetTick();

  if (huart == &huart4)
  {
    Protocol_FeedByte(&pi_command, pi_rx_byte, now);
    HAL_UART_Receive_IT(&huart4, &pi_rx_byte, 1U);
  }
  else if (huart == &huart3)
  {
    GPS_FeedByte(&gps, gps_rx_byte, now);
    HAL_UART_Receive_IT(&huart3, &gps_rx_byte, 1U);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  /* Clear the error flags first (SR read, then DR read). HAL only reads DR when RXNE is set: an
     overrun caught with RXNE already clear left ORE set, and re-arming RXNEIE on it fired the
     interrupt again at once, for ever. Seen on the stand (2026-10-18): stuck in USART3, the GPS,
     with SR 0xD8; the main loop never ran again, no telemetry, no PE4. */
  __HAL_UART_CLEAR_OREFLAG(huart);
  /* An overrun makes HAL abort the interrupt reception. Re-arm the GPS byte so the
     fix source does not stay silent until the next reset (BUSY if HAL kept it armed). */
  if (huart == &huart3) (void)HAL_UART_Receive_IT(&huart3, &gps_rx_byte, 1U);
  /* Same for the Pi link: without this one overrun leaves UART4 deaf until reset. */
  else if (huart == &huart4) (void)HAL_UART_Receive_IT(&huart4, &pi_rx_byte, 1U);
}

/* HAL's busy wait, but once the scheduler runs a blocking driver delay (BNO055 re-init ~0.7..2 s,
   SX127x reset) sleeps the calling task instead of spinning: lower priority tasks keep running. */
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

/* vTaskDelayUntil without the burst of catch-up runs after a step overran (IMU re-init). */
static void wait_next_period(TickType_t *wake, TickType_t period)
{
  if ((TickType_t)(xTaskGetTickCount() - *wake) >= period) *wake = xTaskGetTickCount();
  vTaskDelayUntil(wake, period);
}

/* 10 ms: sensors, IMU watchdog, control law, actuators, the Pi's TXD events (the old CONTROL_PERIOD_MS
   block of the superloop, unchanged). Highest priority: the boat's safety lives here. */
void StartControlTask(void *argument)
{
  (void)argument;
  TickType_t wake = xTaskGetTickCount();
  for (;;)
  {
    osMutexAcquire(dataMutexHandle, osWaitForever);
    uint32_t now = HAL_GetTick();
    /* The BNO055 and INA226 now have separate I2C buses; recover one without blocking the other. */
    bool imu_bus_ok = I2cBus_Ready(&hi2c3, now);
    bool battery_bus_ok = I2cBus_Ready(&hi2c1, now);
    bool imu_read = imu_bus_ok && IMU_Read(&imu);
    if (imu_read) control.last_imu_ms = now;
    else if (!imu_bus_ok) imu.valid = false;
    ImuWatchdog_OnRead(&imu_watchdog, imu_read, now);
    if (battery_bus_ok) Battery_Tick(now);
#if !HW_TEST_ENABLED
    /* The BNO055 lost, or reset by itself: started again. That blocks ~0.7..2 s, so every motor is
       stopped first (HwTest never does it: its motor time limit would stall meanwhile). A lost
       IMU has disarmed the boat already; only BENCH_IGNORE_IMU drives on without one, and the
       stand is then left driving. A sensor that reset itself reads zeros that look fresh: that
       one is stopped and started again whatever the boat does. */
    if (imu_bus_ok && ImuWatchdog_CheckDue(&imu_watchdog, now))
      ImuWatchdog_OnModeCheck(&imu_watchdog, IMU_SensorReset(), now);
    bool driving = control.operating_mode == 'A';
    if (ImuWatchdog_ReinitDue(&imu_watchdog, now) && (!driving || imu_watchdog.cause == IMU_CAUSE_MODE))
    {
      Control_Stop(&control);
      if (!imu_bus_ok) I2cBus_Recover(&hi2c3);
      bool ok = IMU_Init();
      now = HAL_GetTick();
      ImuWatchdog_OnReinit(&imu_watchdog, ok, now);
      imu.valid = false;     /* fresh again only after the next good read */
    }
#endif
#if HW_TEST_ENABLED
    HwTest_Tick(now);
#else
    control.hold = LoraBeacon_Hold();
    Control_Tick(&control, &pi_command, &imu, now);
    Lights_Manual(pi_command.mode == NAV_MANUAL, pi_command.man_lights);
    Camera_Tick(&pi_command, now);
    Buzzer_Tick(now);
    report_events(now);
#endif
    /* SOS output (old PD13) has no pin in Pinout (Hy) yet. */

    /* Every TXD queued since the last tick: several come back to back when people are confirmed together. */
    txd_event_t txd;
    while (TxdQueue_Pop(&pi_command.txd, &txd))
    {
      char ack[40];
      snprintf(ack, sizeof(ack), "%u,TXD,ACCEPTED", txd.sequence);
      Protocol_Send(&huart4, "ACK", ack);
      LoraBeacon_SetVictims(txd.victims, now);
      if (txd.victim_report)
        LoraBeacon_ReportVictim(txd.has_pos, txd.lat_e6, txd.lon_e6, txd.risk, txd.confidence_pct, now);
    }
    osMutexRelease(dataMutexHandle);
    wait_next_period(&wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
  }
}

/* Every 1 ms: the non-blocking SX127x state machine (the superloop called it on every pass). */
void StartLoraTask(void *argument)
{
  (void)argument;
  for (;;)
  {
    osMutexAcquire(dataMutexHandle, osWaitForever);
    LoraBeacon_Tick(HAL_GetTick());
    osMutexRelease(dataMutexHandle);
    osDelay(1U);
  }
}

/* 100 ms: $IMU/$GPS/$SYS to the Pi or a PC on UART4, the LoRa diagnostics, $RTE/$LNK/$SKP. */
void StartTelemetryTask(void *argument)
{
  (void)argument;
  uint16_t sequence = 0U;
  TickType_t wake = xTaskGetTickCount();
  for (;;)
  {
    wait_next_period(&wake, pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    osMutexAcquire(dataMutexHandle, osWaitForever);
    uint32_t now = HAL_GetTick();
#if PI_LINK_TEST_ENABLED
    char payload[48];
    snprintf(payload, sizeof(payload), "%u,%lu,HELLO_PI", ++sequence, (unsigned long)now);
    Protocol_Send(&huart4, "TST", payload);
#else
    send_telemetry(++sequence);
    /* Diagnostics for the dashboard, sent over LoRa every LORA_DIAG_PERIOD_MS (App/diag_frame.h). */
    diag_t diag = { 0 };
    char reason[sizeof(pi_command.pi_reason)];
    memcpy(reason, pi_command.pi_reason, sizeof(reason));   /* the UART interrupt writes it */
    reason[sizeof(reason) - 1U] = '\0';
    bool pi_heard = pi_command.pi_link_ok && (uint32_t)(now - pi_command.last_hbt_ms) <= DIAG_PI_SILENT_MS;
    Diag_SetPi(&diag, pi_heard, reason, pi_command.pi_mission, pi_command.pi_wp, pi_command.pi_wp_total);
    diag.has_fps = pi_heard && pi_command.pi_fps_x10 >= 0;
    diag.fps_x10 = diag.has_fps ? (uint16_t)pi_command.pi_fps_x10 : 0U;
    diag.arm_block = heading_debug.arm_block;
    diag.drive_block = heading_debug.block;
    diag.has_battery = battery_debug.ok != 0U;
    diag.volts = battery_debug.volts;
    diag.amps = battery_debug.amps;
    diag.i2c_recoveries = i2c_bus_debug.recoveries;
    diag.imu_reinits = imu_watchdog.attempts;
    LoraBeacon_SetDiag(&diag);
    /* Route from the dashboard over LoRa: one $RTE line a period until the Pi's $HBT confirms it. */
    char route_line[180];
    LoraBeacon_SetPiRouteRev(pi_command.route_rev);
    if (LoraBeacon_NextPiRouteLine(sequence, now, route_line, sizeof(route_line)))
      Protocol_Send(&huart4, "RTE", route_line);
    /* Once a second the shore link and the way home ($LNK): the Pi takes the boat home when it is lost. */
    if (sequence % (1000U / TELEMETRY_PERIOD_MS) == 0U &&
        LoraBeacon_LinkLine(sequence, now, route_line, sizeof(route_line)) > 0U)
      Protocol_Send(&huart4, "LNK", route_line);
    /* A person another boat looks after (docs/victim-claim.md): $SKP once, the Pi leaves them alone. */
    if (LoraBeacon_SkipLine(sequence, route_line, sizeof(route_line)) > 0U)
      Protocol_Send(&huart4, "SKP", route_line);
#endif
    osMutexRelease(dataMutexHandle);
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
   and draws it outside, so the slow SPI never holds up control. Lowest priority, only it uses SPI1. */
void StartUiTask(void *argument)
{
  (void)argument;
  uint8_t page = UI_PAGE_IMU;
  bool clear = true;
  (void)ST7735_Init(&tft);   /* no MISO: a missing panel cannot be detected, drawing is then harmless */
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
    snap.imu_valid = control.last_imu_ms != 0U && (uint32_t)(now - control.last_imu_ms) <= IMU_TIMEOUT_MS;
    snap.heading_deg = imu.heading_deg;
    snap.roll_deg = imu.roll_deg;
    snap.pitch_deg = imu.pitch_deg;
    snap.calib_sys = imu.calibration;
    snap.calib_mag = imu.mag_calibration;
    snap.battery_ok = battery_debug.ok != 0U;
    snap.volts = battery_debug.volts;
    snap.amps = battery_debug.amps;
    snap.mode = control.operating_mode;
    snap.arm_block = heading_debug.arm_block;
    snap.presses = control.confirm.presses;
    snap.uptime_ms = now;
    snap.heap_free_bytes = (uint32_t)xPortGetFreeHeapSize();
    /* Formatted under the mutex too: newlib's %f mallocs without a lock, and every other task that
       prints floats (telemetry, LoRa frames) does so holding this mutex. The Proteus build hung when
       two tasks formatted floats at once. */
    char lines[8][UI_LINE_CHARS + 1];
    size_t n = UiPages_Format(page, &snap, lines, 8U);
    osMutexRelease(dataMutexHandle);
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
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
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
#if !HW_TEST_ENABLED
  if (Actuators_EscsStarted()) Actuators_Stop();   /* never hang with the last throttle on */
#endif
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
