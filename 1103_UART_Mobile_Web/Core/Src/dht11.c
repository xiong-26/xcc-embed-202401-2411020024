/* Chapter 17 single-wire protocol, asynchronous adaptation for Chapter 11.
 * PC13 open drain, external R25 pull-up. No interrupt masking or busy waits.
 * DWT timestamps edges; first high pulse is sensor response, next 40 are data.
 * The task state machine never blocks the main loop: serial RX, the software
 * clock and the digital-tube scan keep running while a sample is in progress.
 */
#include "dht11.h"

volatile DHT11_State dht11;

static volatile uint32_t pulses[41], rise;
static volatile uint8_t count, armed, saw_rise, saw_low;
static uint8_t phase;
static uint32_t stamp;

/* Bit-band alias of GPIOC ODR bit 13 (open-drain data line). */
#define DQ_OUT (*(volatile uint32_t *)(0x42000000UL + ((GPIOC_BASE + 0x14UL - 0x40000000UL) * 32UL) + 13UL * 4UL))

void DHT11_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  DQ_OUT = 1;                       /* release bus, pull-up keeps it high */
  g.Pin = GPIO_PIN_13;
  g.Mode = GPIO_MODE_OUTPUT_OD;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &g);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  stamp = HAL_GetTick();
  phase = 0;
}

void DHT11_EdgeIRQ(void)
{
  uint32_t now = DWT->CYCCNT;

  if (!armed) return;

  if (GPIOC->IDR & GPIO_PIN_13)
  {
    if (saw_low) { rise = now; saw_rise = 1; }
  }
  else
  {
    saw_low = 1;
    if (saw_rise && count < 41) { pulses[count++] = now - rise; saw_rise = 0; }
  }
}

void DHT11_Task(void)
{
  uint32_t now = HAL_GetTick();

  if (phase == 0)
  {
    /* At least 2 s between two communications. */
    if ((uint32_t)(now - stamp) < 2100U) return;

    GPIO_InitTypeDef g = {0};
    EXTI->IMR &= ~GPIO_PIN_13;
    armed = 0;
    DQ_OUT = 0;                     /* start signal: pull low */
    g.Pin = GPIO_PIN_13;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &g);
    stamp = now;
    phase = 1;
    dht11.attempts++;
    return;
  }

  if (phase == 1)
  {
    /* Keep the start signal low for at least 18 ms. */
    if ((uint32_t)(now - stamp) < 20U) return;

    GPIO_InitTypeDef g = {0};
    count = 0;
    saw_low = 0;
    saw_rise = 0;
    armed = 1;
    g.Pin = GPIO_PIN_13;
    g.Mode = GPIO_MODE_IT_RISING_FALLING;
    g.Pull = GPIO_NOPULL;
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_13);
    HAL_GPIO_Init(GPIOC, &g);       /* switching to input releases the line */
    DQ_OUT = 1;
    stamp = now;
    phase = 2;
    return;
  }

  /* phase 2: wait for the response + 40 data bits (about 5 ms). */
  if (count < 41 && (uint32_t)(now - stamp) < 10U) return;

  armed = 0;
  EXTI->IMR &= ~GPIO_PIN_13;

  uint8_t raw[5] = {0};
  uint8_t status = 1;

  if (count == 41)
  {
    status = 0;
    for (unsigned i = 0; i < 40; i++)
    {
      uint32_t us = pulses[i + 1] / (SystemCoreClock / 1000000UL);
      if (us < 15U || us > 100U) status = 2;
      raw[i / 8] = (uint8_t)((raw[i / 8] << 1) | (us > 48U ? 1U : 0U));
    }
    if ((uint8_t)(raw[0] + raw[1] + raw[2] + raw[3]) != raw[4]) status = 3;
  }

  if (status == 0)
  {
    for (unsigned i = 0; i < 5; i++) dht11.raw[i] = raw[i];
    dht11.valid = 1;
    dht11.successes++;
  }
  else
  {
    dht11.failures++;
    /* A CPU halt (debugger breakpoint) can stretch the edge timing. */
    if ((uint32_t)(now - stamp) > 5000U)
    {
      dht11.debug_timeouts++;
      status = 4;
    }
  }

  dht11.status = status;
  dht11.new_sample = 1;         /* main loop emits one ENV or ERR line */
  stamp = HAL_GetTick();
  phase = 0;
}
