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
  *
  * ---------------------------------------------------------------------------
  *  V2 修订（本次修复，逐条对应"原 main.c 的问题"）：
  *   [F1] 按键中断里调用 HAL_Delay(20) 会死锁：EXTI 优先级 2 高于 SysTick 的
  *        15，SysTick 无法抢占，HAL_GetTick() 永不递增，程序在中断里死等。
  *        现象：按任意一个调时键，LCD/时钟/串口全部停止 → 实验无法继续。
  *        修复：中断里只置事件标志，消抖与改值放到主循环 App_KeyTask()。
  *   [F2] DsgShowTime() 每次调用内部 6 次 HAL_Delay(1)，主循环每轮至少被
  *        阻塞 6 ms，直接影响 DHT11 的 10 ms 采样窗口与串口 ACK 时延。
  *        修复：改为 TIM7 1 ms 中断里的单步扫描（Dsg_ScanStep），主循环只
  *        更新时间缓存（Dsg_SetTime），不再阻塞。
  *   [F3] ENV 用 "%.1f" 依赖浮点 printf（AC6 未开 MicroLIB/浮点支持时输出
  *        空或乱码），且 DHT11 温度符号位（raw[3] bit7）未处理，负温会显示
  *        成 255-x。修复：改为整数拼装，并单独处理符号位。
  *   [F4] LCD_UpdateDate() 用 WeekName[dt.week - 1]，若 week 为 0 会越界读；
  *        修复：取值前夹紧到 1..7。
  *   [F5] 校时提交后未强制刷新界面，秒值不变时 LCD 仍显示旧时间；
  *        修复：提交后复位显示缓存并清零 TIM6 计数器，使整秒对齐。
  *   [F6] 下行字节中途丢失会使 pkt_pos 长期停在 1..6，之后每一包都错位；
  *        修复：残包空闲 100 ms 自动丢弃（不影响上位机 0xFF 探测流程）。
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

#define KEY_LOCKOUT_MS  200U        /* 按键消抖 + 连按间隔 */
#define PACKET_IDLE_MS  100U        /* [F6] 残包空闲丢弃门限 */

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
static uint32_t rx_last_tick = 0;

/* Sample sequence number reported in ENV lines. */
static uint16_t env_seq = 0;

/* 1-second flag set by TIM6 interrupt. */
static volatile uint8_t tick_1s = 0;

/* [F1] Keys are only flagged in the EXTI callback, handled in the main loop. */
static volatile uint8_t key_evt_hour = 0;
static volatile uint8_t key_evt_min  = 0;
static volatile uint8_t key_evt_sec  = 0;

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
static void App_KeyTask(void);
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
    rx_last_tick = HAL_GetTick();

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

  /* [F6] 残包空闲超时丢弃：一个下行字节丢失后 pkt_pos 会长期停在 1..6，
   *      之后每一包都错位，只能靠上位机 0xFF 探测。这里主动回到包首，
   *      使设备在空闲后自己恢复边界（探测流程仍然有效，二者不冲突）。 */
  if ((pkt_pos != 0U) && ((uint32_t)(HAL_GetTick() - rx_last_tick) > PACKET_IDLE_MS))
  {
    pkt_pos = 0;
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
  /* [F5] 从 0 开始重新计一秒，避免提交瞬间多/少走一秒。 */
  __HAL_TIM_SET_COUNTER(&htim6, 0U);
  HAL_TIM_Base_Start_IT(&htim6);

  /* [F5] 强制刷新，保证 LCD 立刻显示新时间与日期。 */
  last_sec_shown    = 0xFF;
  last_date_pending = 1;
  last_status_str[0] = '\0';
}

/**
  * @brief  Emit one ENV (valid) or ERR (failed) line for the latest DHT11
  *         communication.  The host keeps the last valid sample on ERR.
  *         [F3] 全部用整数拼装：不依赖 printf 的浮点支持。
  */
static void App_ReportDHT11(void)
{
  char line[TX_LINE_MAX];

  if (!dht11.new_sample) return;
  dht11.new_sample = 0;

  if (dht11.status == 0U && dht11.valid)
  {
    unsigned t_int = (unsigned)dht11.raw[2];
    unsigned t_dec = (unsigned)(dht11.raw[3] & 0x0FU);
    unsigned h_int = (unsigned)dht11.raw[0];
    unsigned h_dec = (unsigned)dht11.raw[1];
    const char *sign = ((dht11.raw[3] & 0x80U) != 0U) ? "-" : "";

    snprintf(line, sizeof(line), "ENV,%u,%s%u.%u,%u.%u,OK",
             (unsigned)(++env_seq), sign, t_int, t_dec, h_int, h_dec);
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
  else if (htim->Instance == TIM7)
  {
    /* [F2] 数码管动态扫描放在 1 ms 时基中断里，单步点亮一位，
     *      主循环不再被 6 ms 延时阻塞。 */
    Dsg_ScanStep();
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
  uint8_t w = dt.week;

  /* [F4] week 非法时夹紧，避免 WeekName[] 越界读取。 */
  if (w < 1U || w > 7U) w = 1U;

  snprintf(buf, sizeof(buf), "%04u-%02u-%02u  %s",
           (unsigned)(2000U + dt.y), (unsigned)dt.mon, (unsigned)dt.day,
           WeekName[w - 1U]);

  LCD_FillRect(16, 170, LCD_WIDTH - 32, 20, LCD_BLUE);
  LCD_ShowString(16, 170, buf, LCD_WHITE, LCD_BLUE, 1);
  last_date_pending = 0;
}

static void LCD_UpdateDHT11(void)
{
  char buf[40];

  /* 始终绘制数值行：无有效样本时显示 --.-，方便判断程序是否在跑。
   * [F3] 带符号显示，符号位在 raw[3] 的 bit7。 */
  if (dht11.valid)
  {
    unsigned t_int = (unsigned)dht11.raw[2];
    unsigned t_dec = (unsigned)(dht11.raw[3] & 0x0FU);
    if ((dht11.raw[3] & 0x80U) != 0U)
      snprintf(buf, sizeof(buf), "Temp: -%u.%u C", t_int, t_dec);
    else
      snprintf(buf, sizeof(buf), "Temp: %u.%u C", t_int, t_dec);
  }
  else
  {
    snprintf(buf, sizeof(buf), "Temp: --.- C");
  }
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

/**
  * @brief  [F1] 中断里绝不延时、绝不等待：只记录"哪个键被按下"。
  *         EXTI 优先级 2 高于 SysTick 的 15，在这里调用 HAL_Delay() 会因
  *         SysTick 无法抢占而永久卡死。
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_0)      key_evt_hour = 1U;
  else if (GPIO_Pin == GPIO_PIN_1) key_evt_min  = 1U;
  else if (GPIO_Pin == GPIO_PIN_2) key_evt_sec  = 1U;
}

/**
  * @brief  主循环里做软件消抖并修改时钟（本地调时，网络异常也照常工作）。
  */
static void App_KeyTask(void)
{
  static uint32_t last_action = 0;
  uint32_t now = HAL_GetTick();

  if ((uint32_t)(now - last_action) < KEY_LOCKOUT_MS) return;

  if (key_evt_hour)
  {
    key_evt_hour = 0;
    if (++dt.hour >= 24U) dt.hour = 0;
    last_action = now;
    last_sec_shown = 0xFF;
  }
  else if (key_evt_min)
  {
    key_evt_min = 0;
    if (++dt.min >= 60U) dt.min = 0;
    last_action = now;
    last_sec_shown = 0xFF;
  }
  else if (key_evt_sec)
  {
    key_evt_sec = 0;
    if (++dt.sec >= 60U) dt.sec = 0;
    last_action = now;
    last_sec_shown = 0xFF;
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

  /* [F2] 数码管内容通过缓存交给 TIM7 中断扫描，主循环不阻塞。 */
  Dsg_SetTime(dt.hour, dt.min, dt.sec);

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

    /* Local key adjustment (debounced outside the interrupt). */
    App_KeyTask();

    /* DHT11 non-blocking acquisition task (2 s interval internally). */
    DHT11_Task();

    /* Digital tube: hand the current time to the TIM7 scanner. */
    Dsg_SetTime(dt.hour, dt.min, dt.sec);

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
