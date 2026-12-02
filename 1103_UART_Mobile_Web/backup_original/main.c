/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 实验7 串口上报与手机网页监测（从机固件）
  *
  *   保留实验6全部本地功能：
  *     - DHT11(PC13) 周期采集 + ILI9341 LCD(FSMC NE4) 显示
  *     - TIM6 软件时钟（无RTC，复位回初值，不自动跨日）
  *     - TIM7 数码管扫描、PE0/PE1/PE2 按键调时
  *
  *   新增业务协议（USART1 115200-8-N-1，经板载USB串口桥到电脑）：
  *     - 上行（设备->电脑，按行，LF结束）：
  *         HELLO,STM32F407ZET6,LAB7           上电就绪
  *         ENV,<seq>,<temp>,<humi>,OK         一次有效采样
  *         ERR,DHT11,<status>                 一次失败采样（保留旧值）
  *         ACK,<count>                        每收到一个下行字节回一条
  *         TIME,OK / TIME,INVALID             七字节日期包校验结果
  *     - 下行（电脑->设备）：
  *         7 字节原始日期时间 [yy,mon,day,week,hour,min,sec]
  *         每字节回一条 ACK,<count>；第 7 字节后回 TIME,OK/INVALID。
  *         探测阶段使用 7 个 0xFF（每个字段非法），只产生 TIME,INVALID，
  *         不写入时钟；上位机据此恢复组包边界后再发真实日期。
  *
  *   ACK 改为文本行，不能继续用实验6"单个计数字节"的旧方式读取：
  *   旧脚本按 7 个原始 ACK 字节对齐，会把文本内容误判为日期字节，
  *   且文本行中的 LF 与 ENV 行边界冲突，必须同步改用按行解析。
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "gpio.h"
#include "usart.h"
#include "tim.h"
#include "fsmc.h"
#include "lcd.h"
#include "dsg.h"
#include "dht11.h"

#include <stdio.h>
#include <string.h>

/* Private define ------------------------------------------------------------*/
#define RX_QUEUE_SIZE   128U        /* one slot kept free: 127 bytes capacity */
#define PACKET_LEN      7U
#define TX_LINE_MAX     96U

/* Week names: index 0..6 = Monday..Sunday (input range 1..7). */
static const char *const WeekName[7] =
{
  "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"
};

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
TIM_HandleTypeDef  htim6;
TIM_HandleTypeDef  htim7;

/* Software clock state. y is the last two digits (0..99 -> 2000..2099). */
typedef struct
{
  volatile uint8_t y, mon, day, week, hour, min, sec;
} DateTime;

/* 顺序：y, mon, day, week, hour, min, sec */
static volatile DateTime dt = {26, 11, 28, 6, 9, 41, 33};

/* USART receive queue (written by IRQ, read by main loop). */
static volatile uint8_t  rx_queue[RX_QUEUE_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static volatile uint16_t rx_overruns = 0;

/* Packet assembly and cumulative ACK counter (independent of packet pos). */
static uint8_t  packet[PACKET_LEN];
static uint8_t  pkt_pos = 0;
static uint8_t  ack_count = 0;

/* Sample sequence number reported in ENV lines. */
static uint16_t env_seq = 0;

/* 1-second flag set by TIM6 interrupt. */
static volatile uint8_t tick_1s = 0;

/* Single-byte IT reception buffer (shared by both UART callbacks). */
static uint8_t rx_byte;

/* Display cache to avoid unnecessary redraws. */
static uint8_t  last_sec_shown = 0xFF;
static uint8_t  last_date_pending = 1;
static char     last_temp_str[24] = "";
static char     last_humi_str[24] = "";
static char     last_status_str[32] = "";

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);

static void App_RxIRQ(uint8_t byte);
static void App_UartTask(void);
static void App_SendLine(const char *line);
static void App_ReportDHT11(void);
static uint8_t IsLeapYear(uint16_t y);
static uint8_t DaysInMonth(uint16_t y, uint8_t m);
static uint8_t Packet_IsValid(const uint8_t *p);
static void Packet_Commit(const uint8_t *p);
static void Clock_Tick1s(void);
static void LCD_ShowStaticLayout(void);
static void LCD_UpdateTime(void);
static void LCD_UpdateDate(void);
static void LCD_UpdateDHT11(void);

/* ========================================================================== */
/*                              USART helpers                                  */
/* ========================================================================== */

/**
  * @brief  Send one LF-terminated text line over USART1 (blocking, short).
  */
static void App_SendLine(const char *line)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)strlen(line), 0xFFFF);
  HAL_UART_Transmit(&huart1, (uint8_t *)"\n", 1U, 0xFFFF);
}

/**
  * @brief  Called from HAL_UART_RxCpltCallback (interrupt context).
  *         Only stores the byte and re-arms reception; no parsing here.
  */
static void App_RxIRQ(uint8_t byte)
{
  uint16_t next = (uint16_t)((rx_head + 1U) % RX_QUEUE_SIZE);

  if (next != rx_tail)
  {
    rx_queue[rx_head] = byte;
    rx_head = next;
  }
  else
  {
    rx_overruns++;
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    App_RxIRQ(rx_byte);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

/**
  * @brief  Main-loop task: drain the queue, assemble 7-byte packets, validate,
  *         commit, and emit one text ACK line per processed byte.
  *         The 7th byte of a packet triggers TIME,OK / TIME,INVALID.
  */
static void App_UartTask(void)
{
  char line[TX_LINE_MAX];

  while (rx_tail != rx_head)
  {
    uint8_t b = rx_queue[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1U) % RX_QUEUE_SIZE);

    packet[pkt_pos++] = b;

    /* One cumulative ACK line per byte; wraps naturally at 256. */
    snprintf(line, sizeof(line), "ACK,%u", (unsigned)ack_count);
    ack_count++;
    App_SendLine(line);

    if (pkt_pos >= PACKET_LEN)
    {
      uint8_t valid = Packet_IsValid(packet);
      pkt_pos = 0;

      if (valid)
      {
        Packet_Commit(packet);
        last_date_pending = 1;
        App_SendLine("TIME,OK");
      }
      else
      {
        /* 探测包 0xFF 与非法日期都统一回 INVALID，不写入时钟。
         * 探测阶段的 INVALID 属于正常步骤，上位机会单独处理。 */
        App_SendLine("TIME,INVALID");
      }
    }
  }
}

static uint8_t IsLeapYear(uint16_t y)
{
  return (((y % 4U == 0U) && (y % 100U != 0U)) || (y % 400U == 0U)) ? 1U : 0U;
}

static uint8_t DaysInMonth(uint16_t y, uint8_t m)
{
  static const uint8_t dim[12] =
    {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};

  if (m < 1U || m > 12U) return 0;
  if (m == 2U && IsLeapYear(y)) return 29;
  return dim[m - 1U];
}

/**
  * @brief  Validate the full 7-byte packet before touching any state.
  *         p[0]=year(0..99), p[1]=month(1..12), p[2]=day,
  *         p[3]=week(1..7), p[4]=hour(0..23), p[5]=min, p[6]=sec.
  *         0xFF 在每个字段都越界，因此探测包必然 INVALID。
  */
static uint8_t Packet_IsValid(const uint8_t *p)
{
  uint16_t year = 2000U + p[0];

  if (p[1] < 1U || p[1] > 12U) return 0;
  if (p[2] < 1U || p[2] > DaysInMonth(year, p[1])) return 0;
  if (p[3] < 1U || p[3] > 7U) return 0;
  if (p[4] > 23U || p[5] > 59U || p[6] > 59U) return 0;
  return 1;
}

/**
  * @brief  Atomically publish a validated packet into the clock state.
  */
static void Packet_Commit(const uint8_t *p)
{
  HAL_TIM_Base_Stop_IT(&htim6);
  dt.y    = p[0];
  dt.mon  = p[1];
  dt.day  = p[2];
  dt.week = p[3];
  dt.hour = p[4];
  dt.min  = p[5];
  dt.sec  = p[6];
  HAL_TIM_Base_Start_IT(&htim6);
}

/**
  * @brief  Emit one ENV (valid) or ERR (failed) line for the latest DHT11
  *         communication.  The host keeps the last valid sample on ERR.
  */
static void App_ReportDHT11(void)
{
  char line[TX_LINE_MAX];

  if (!dht11.new_sample) return;
  dht11.new_sample = 0;

  if (dht11.status == 0 && dht11.valid)
  {
    float temp = (float)dht11.raw[2] + (float)(dht11.raw[3] & 0x0FU) / 10.0f;
    float humi = (float)dht11.raw[0] + (float)dht11.raw[1] / 10.0f;
    snprintf(line, sizeof(line), "ENV,%u,%.1f,%.1f,OK",
             (unsigned)(++env_seq), temp, humi);
  }
  else
  {
    snprintf(line, sizeof(line), "ERR,DHT11,%u", (unsigned)dht11.status);
  }
  App_SendLine(line);
}

/* ========================================================================== */
/*                            Software clock (TIM6)                            */
/* ========================================================================== */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    tick_1s = 1;
  }
}

static void Clock_Tick1s(void)
{
  /* PF0 心跳 LED：每秒翻转，肉眼可见程序是否在跑。 */
  HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_0);

  /* Midnight: hh:mm:ss wraps to zero, date stays unchanged (basic version). */
  if (++dt.sec >= 60U)
  {
    dt.sec = 0;
    if (++dt.min >= 60U)
    {
      dt.min = 0;
      if (++dt.hour >= 24U)
      {
        dt.hour = 0;
      }
    }
  }
}

/* ========================================================================== */
/*                                  LCD UI                                     */
/* ========================================================================== */

static void LCD_ShowStaticLayout(void)
{
  LCD_Clear(LCD_BLUE);
  LCD_FillRect(0, 0, LCD_WIDTH, 26, LCD_WHITE);
  LCD_ShowString(48, 5, "Serial To Web - Lab7", LCD_BLACK, LCD_WHITE, 1);

  LCD_FillRect(24, 32, 272, 36, LCD_GREEN);
}

static void LCD_UpdateTime(void)
{
  char buf[16];

  snprintf(buf, sizeof(buf), "%02u:%02u:%02u",
           (unsigned)dt.hour, (unsigned)dt.min, (unsigned)dt.sec);
  LCD_ShowString(96, 38, buf, LCD_WHITE, LCD_GREEN, 2);
}

static void LCD_UpdateDate(void)
{
  char buf[48];

  snprintf(buf, sizeof(buf), "%04u-%02u-%02u  %s",
           (unsigned)(2000U + dt.y), (unsigned)dt.mon, (unsigned)dt.day,
           WeekName[dt.week - 1U]);

  LCD_FillRect(16, 170, LCD_WIDTH - 32, 20, LCD_BLUE);
  LCD_ShowString(16, 170, buf, LCD_WHITE, LCD_BLUE, 1);
  last_date_pending = 0;
}

static void LCD_UpdateDHT11(void)
{
  char buf[40];

  /* 始终绘制数值行：无有效样本时显示 --.-，方便判断程序是否在跑。 */
  if (dht11.valid)
    snprintf(buf, sizeof(buf), "Temp: %u.%u C",
             (unsigned)dht11.raw[2], (unsigned)(dht11.raw[3] & 0x0FU));
  else
    snprintf(buf, sizeof(buf), "Temp: --.- C");
  if (strcmp(buf, last_temp_str) != 0)
  {
    LCD_FillRect(16, 80, 288, 32, LCD_BLUE);
    LCD_ShowString(16, 80, buf, LCD_WHITE, LCD_BLUE, 2);
    strcpy(last_temp_str, buf);
  }

  if (dht11.valid)
    snprintf(buf, sizeof(buf), "Humi: %u.%u %%RH",
             (unsigned)dht11.raw[0], (unsigned)dht11.raw[1]);
  else
    snprintf(buf, sizeof(buf), "Humi: --.- %%RH");
  if (strcmp(buf, last_humi_str) != 0)
  {
    LCD_FillRect(16, 120, 288, 32, LCD_BLUE);
    LCD_ShowString(16, 120, buf, LCD_WHITE, LCD_BLUE, 2);
    strcpy(last_humi_str, buf);
  }

  if (!dht11.valid && dht11.status == 0)
    snprintf(buf, sizeof(buf), "DHT11: WAIT...");
  else if (dht11.status == 0)
    snprintf(buf, sizeof(buf), "DHT11: OK   try=%u ok=%u",
             (unsigned)dht11.attempts, (unsigned)dht11.successes);
  else if (dht11.status == 4)
    snprintf(buf, sizeof(buf), "DHT11: DEBUG TIMEOUT");
  else
    snprintf(buf, sizeof(buf), "DHT11: ERROR(%u) a=%u",
             (unsigned)dht11.status, (unsigned)dht11.attempts);

  if (strcmp(buf, last_status_str) != 0)
  {
    LCD_FillRect(16, 208, 304, 16, LCD_BLUE);
    LCD_ShowString(16, 208, buf, LCD_WHITE, LCD_BLUE, 1);
    strcpy(last_status_str, buf);
  }
}

/* ========================================================================== */
/*                            Key adjustment (EXTI)                            */
/* ========================================================================== */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  HAL_Delay(20);

  if (HAL_GPIO_ReadPin(GPIOE, GPIO_Pin) == GPIO_PIN_RESET)
  {
    if (GPIO_Pin == GPIO_PIN_0)
    {
      if (++dt.hour >= 24U) dt.hour = 0;
    }
    else if (GPIO_Pin == GPIO_PIN_1)
    {
      if (++dt.min >= 60U) dt.min = 0;
    }
    else if (GPIO_Pin == GPIO_PIN_2)
    {
      if (++dt.sec >= 60U) dt.sec = 0;
    }
  }
}

/* ========================================================================== */
/*                                   main                                      */
/* ========================================================================== */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  FSMC_Init();

  LCD_Init();
  LCD_ShowStaticLayout();
  LCD_UpdateDate();
  LCD_UpdateTime();

  DHT11_Init();

  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_Base_Start_IT(&htim7);

  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

  /* Power-on Helloworld 通知上位机复位并清除旧校时提示。 */
  App_SendLine("HELLO,STM32F407ZET6,LAB7");

  while (1)
  {
    /* Serial receive/parse/ACK (interrupt bytes -> queue). */
    App_UartTask();

    /* Report latest DHT11 sample (ENV or ERR) exactly once. */
    App_ReportDHT11();

    /* Software clock, 1 s tick from TIM6. */
    if (tick_1s)
    {
      tick_1s = 0;
      Clock_Tick1s();
    }

    /* DHT11 non-blocking acquisition task (2 s interval internally). */
    DHT11_Task();

    /* Digital tube scan (cooperative refresh). */
    DsgShowTime(dt.hour, dt.min, dt.sec);

    /* LCD refresh only when values change. */
    if (dt.sec != last_sec_shown)
    {
      last_sec_shown = dt.sec;
      LCD_UpdateTime();
      /* 每秒强制刷新状态行，让采集计数可见 */
      last_status_str[0] = '\0';
    }
    if (last_date_pending) LCD_UpdateDate();

    LCD_UpdateDHT11();
  }
}

/* ========================================================================== */
/*                          Peripheral initialisation                          */
/* ========================================================================== */

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);
  HAL_NVIC_SetPriority(EXTI1_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);
  HAL_NVIC_SetPriority(EXTI2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
}

void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

void MX_TIM6_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};

  __HAL_RCC_TIM6_CLK_ENABLE();
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8400 - 1;       /* 84 MHz / 8400 = 10 kHz */
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 10000 - 1;         /* 10 kHz / 10000 = 1 Hz */
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK) Error_Handler();
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim6, &sClockSourceConfig) != HAL_OK) Error_Handler();
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

void MX_TIM7_Init(void)
{
  __HAL_RCC_TIM7_CLK_ENABLE();
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 84 - 1;         /* 84 MHz / 84 = 1 MHz */
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 1000 - 1;          /* 1 kHz -> 1 ms scan base */
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK) Error_Handler();
  HAL_NVIC_SetPriority(TIM7_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(TIM7_IRQn);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file; (void)line;
}
#endif /* USE_FULL_ASSERT */
