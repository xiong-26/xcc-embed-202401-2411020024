#include "main.h"
#include "tim.h"
#include "gpio.h"
#include "fsmc.h"
#include <stdio.h>
#include <string.h>

/* USER CODE BEGIN Includes */
#include "lcd.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
/* 1 ms 应用节拍（TIM6 更新中断累加，HAL 时基仍为 SysTick） */
volatile uint32_t g_ms_tick = 0;
/* EXTI 回调只置候选标志，主循环取走并清零 */
volatile uint8_t  g_key_candidate = 0;

/* 呼吸周期：基础版 2000 ms；4 s 验证版把下面改成 4000 即可 */
#define BREATH_PERIOD_MS   2000U
/* 固定占空比测试开关：置 1 时禁用灯效对 CCR1 的持续修改 */
#define FIXED_DUTY_TEST    0U
#if FIXED_DUTY_TEST
#define FIXED_CCR          400U
#endif

#define PWM_MAX_CCR        800U
#define BLINK_HALF_MS      500U
#define DEBOUNCE_MS        20U

typedef enum {
    MODE_ALWAYS_ON = 0,   /* 常亮 */
    MODE_BLINK,           /* 闪烁 */
    MODE_BREATH           /* 呼吸 */
} LedMode;

static LedMode  g_mode = MODE_ALWAYS_ON;
static uint16_t g_ccr  = PWM_MAX_CCR;      /* 当前 CCR1 */
/* 呼吸相位：Q16 定点，0..2*800 表示 0->800->0 一个完整来回 */
static uint32_t g_breath_phase = 0;
static uint32_t g_mode_tick = 0;
static uint32_t g_lcd_tick = 0;
static char     g_lcd_buf[32];
/* USER CODE END PV */

void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static uint8_t Key_TakeCandidate(void);
static void Key_Task(void);
static void Mode_Apply(LedMode m);
static void Led_Task(void);
static void LCD_ShowStatus(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/* 短临界区：取走并清零候选标志，避免读写交错丢失事件 */
static uint8_t Key_TakeCandidate(void)
{
    uint8_t v;
    __disable_irq();
    v = g_key_candidate;
    g_key_candidate = 0;
    __enable_irq();
    return v;
}

/* 主循环按键处理：1 ms 采样，20 ms 低确认按下，20 ms 高确认释放 */
static void Key_Task(void)
{
    typedef enum { KS_IDLE = 0, KS_PRESS, KS_RELEASE } KeyState;
    static KeyState ks = KS_IDLE;
    static uint32_t t0 = 0;
    uint8_t low = (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_RESET) ? 1U : 0U;
    uint32_t now = g_ms_tick;

    switch (ks) {
    case KS_IDLE:
        if (Key_TakeCandidate()) {
            t0 = now;
            ks = KS_PRESS;
        }
        break;

    case KS_PRESS:
        if (!low) {
            t0 = now;                 /* 抖动回高，重新计时低电平 */
        } else if ((now - t0) >= DEBOUNCE_MS) {
            LedMode next = (LedMode)(((uint8_t)g_mode + 1U) % 3U);
            Mode_Apply(next);         /* 按住期间只切换一次 */
            t0 = now;
            ks = KS_RELEASE;
        }
        break;

    case KS_RELEASE:
        if (low) {
            t0 = now;                 /* 仍按住，保持等待 */
        } else if ((now - t0) >= DEBOUNCE_MS) {
            ks = KS_IDLE;             /* 20 ms 稳定高，确认释放 */
        }
        break;

    default:
        ks = KS_IDLE;
        break;
    }
}

/* 切换模式时合理重置亮度、方向、计时基准 */
static void Mode_Apply(LedMode m)
{
    g_mode = m;
    g_mode_tick = g_ms_tick;
    g_breath_phase = 0;
    switch (m) {
    case MODE_ALWAYS_ON:
        g_ccr = PWM_MAX_CCR;          /* 常亮：有效低电平 100% */
        break;
    case MODE_BLINK:
        g_ccr = PWM_MAX_CCR;
        break;
    case MODE_BREATH:
        g_ccr = 0;
        break;
    default:
        break;
    }
    __HAL_TIM_SetCompare(&htim10, TIM_CHANNEL_1, g_ccr);
}

/* 灯效任务：不阻塞主循环 */
static void Led_Task(void)
{
#if FIXED_DUTY_TEST
    (void)g_mode_tick;
    (void)g_breath_phase;
    g_ccr = FIXED_CCR;                /* 固定占空比测试，避免被灯效覆盖 */
#else
    uint32_t now = g_ms_tick;
    switch (g_mode) {
    case MODE_ALWAYS_ON:
        g_ccr = PWM_MAX_CCR;
        break;

    case MODE_BLINK:
        if ((now - g_mode_tick) >= BLINK_HALF_MS) {
            g_mode_tick = now;
            g_ccr = (g_ccr == PWM_MAX_CCR) ? 0U : PWM_MAX_CCR;
        }
        break;

    case MODE_BREATH: {
        /* 每 1 ms 相位增量 Q16：完整来回 1600 个 CCR 单位 / 周期 ms */
        uint32_t delta = ((uint32_t)(2U * PWM_MAX_CCR) << 16U) / BREATH_PERIOD_MS;
        uint32_t span  = (uint32_t)(2U * PWM_MAX_CCR) << 16U;
        g_breath_phase += delta;
        if (g_breath_phase >= span) g_breath_phase -= span;
        {
            uint16_t p = (uint16_t)(g_breath_phase >> 16U);
            g_ccr = (p <= PWM_MAX_CCR) ? p : (uint16_t)(2U * PWM_MAX_CCR - p);
        }
        break;
    }
    default:
        break;
    }
#endif
    __HAL_TIM_SetCompare(&htim10, TIM_CHANNEL_1, g_ccr);
}

static void LCD_ShowStatus(void)
{
    const char *name = (g_mode == MODE_ALWAYS_ON) ? "ON     " :
                       (g_mode == MODE_BLINK)     ? "BLINK  " : "BREATH ";
    snprintf(g_lcd_buf, sizeof(g_lcd_buf), "MODE:%s", name);
    LCD_ShowString(8, 40, (const u8 *)g_lcd_buf, WHITE, BLUE, 16, 0);
    snprintf(g_lcd_buf, sizeof(g_lcd_buf), "CCR1:%4d / %d", (int)g_ccr, (int)PWM_MAX_CCR);
    LCD_ShowString(8, 72, (const u8 *)g_lcd_buf, WHITE, BLUE, 16, 0);
    snprintf(g_lcd_buf, sizeof(g_lcd_buf), "BREATH PERIOD:%4d ms", (int)BREATH_PERIOD_MS);
    LCD_ShowString(8, 104, (const u8 *)g_lcd_buf, WHITE, BLUE, 16, 0);
    snprintf(g_lcd_buf, sizeof(g_lcd_buf), "DUTY(LOW):%3d %%", (int)(g_ccr * 100U / PWM_MAX_CCR));
    LCD_ShowString(8, 136, (const u8 *)g_lcd_buf, WHITE, BLUE, 16, 0);
}
/* USER CODE END 0 */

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
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_FSMC_Init();
  MX_TIM6_Init();
  MX_TIM10_Init();

  /* USER CODE BEGIN 2 */
  LCD_Init();
  LCD_Clear(BLUE);
  LCD_ShowString(8, 8, (const u8 *)"PWM BREATHING LED / K1", WHITE, BLUE, 16, 0);

  /* TIM6 1 ms 应用节拍；TIM10_CH1 PWM 输出；HAL 时基仍为 SysTick */
  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
  Mode_Apply(MODE_ALWAYS_ON);   /* 上电默认常亮 */
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    Key_Task();                 /* 中断捕获 + 主循环消抖切换 */
    Led_Task();                 /* 非阻塞灯效更新 */
    if ((g_ms_tick - g_lcd_tick) >= 100U) {
        g_lcd_tick = g_ms_tick;
        LCD_ShowStatus();
    }
    /* USER CODE END 3 */
  }
}

/* USER CODE BEGIN 4 */
/* TIM6 1 ms 应用节拍：只累加计数，不做灯效与按键处理 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) g_ms_tick++;
}

/* EXTI 回调：只记录候选事件，不消抖、不跑灯效 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_0) g_key_candidate = 1U;
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1) { }
}
