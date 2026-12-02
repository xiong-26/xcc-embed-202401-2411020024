/**
  ******************************************************************************
  * @file    dsg.c
  * @brief   6-digit common-anode LED display driver (FSMC Bank1 NE3)
  *
  *          The display is mapped to FSMC Bank1.NE3 (0x6800 0000).
  *          D[7:0]  -> segment lines dp,g,f,e,d,c,b,a (common anode, 0 = on)
  *          D[13:8] -> digit select lines DS6..DS1 (0 = digit active)
  *
  *          Digits are scanned dynamically: only one digit is enabled at a
  *          time, the 74HC573 latches the segment code, and by switching
  *          fast enough the six digits appear to be lit simultaneously.
  ******************************************************************************
  */

#include "dsg.h"
#include "main.h"

/* Base address of FSMC Bank1 Sector 3 (NE3) */
#define SEG_ADDR  ((volatile uint16_t *)0x68000000UL)

/* Set to 1 when the digits appear in the reverse order on your board */
#define DSG_REVERSE_DIGIT   0

/* Common-anode segment codes, decimal point off : 0..9 */
static const uint8_t smgduan[10] =
{
  0xC0, 0xF9, 0xA4, 0xB0, 0x99, 0x92, 0x82, 0xF8, 0x80, 0x90
};

/* Digit select lines DS6..DS1, active low */
static const uint8_t smgwei[6] =
{
  0xFE, 0xFD, 0xFB, 0xF7, 0xEF, 0xDF
};

#if (DSG_REVERSE_DIGIT == 1)
/* Reverse order: left-most digit driven by DS6 */
static const uint8_t dsg_map[6] = { 5, 4, 3, 2, 1, 0 };
#else
static const uint8_t dsg_map[6] = { 0, 1, 2, 3, 4, 5 };
#endif

/* Decimal point position: after the hour (index 1) and after the minute (index 3) */
static const uint8_t dsg_dot[6] = { 0, 1, 0, 1, 0, 0 };

/**
  * @brief  Refresh the six digits with hour:minute:second.
  *         Decimal points are shown after the hour and the minute digit.
  *         注意：本函数内部有 6 次 HAL_Delay(1)，属阻塞版本，仅供实验六
  *         兼容保留；实验七主循环使用 Dsg_SetTime() + Dsg_ScanStep()。
  */
void DsgShowTime(uint8_t hour, uint8_t minute, uint8_t second)
{
  uint8_t dg[6];
  uint8_t i;
  uint8_t code;

  dg[0] = (uint8_t)(hour   / 10U);
  dg[1] = (uint8_t)(hour   % 10U);
  dg[2] = (uint8_t)(minute / 10U);
  dg[3] = (uint8_t)(minute % 10U);
  dg[4] = (uint8_t)(second / 10U);
  dg[5] = (uint8_t)(second % 10U);

  for (i = 0; i < 6U; i++)
  {
    code = smgduan[dg[i]];
    if (dsg_dot[i] != 0U)
    {
      code &= 0x7FU;                /* light the decimal point (common anode) */
    }
    *SEG_ADDR = ((uint16_t)smgwei[dsg_map[i]] << 8) | code;
    HAL_Delay(1);
  }
}

/* ---------------------------------------------------------------------------
 * 非阻塞版本的显示缓存与单步扫描（实验七修订版）
 * ------------------------------------------------------------------------- */
static volatile uint8_t dsg_dg[6] = { 0, 0, 0, 0, 0, 0 };
static volatile uint8_t dsg_scan = 0;

/**
  * @brief  只更新时间缓存，不做任何延时；可在主循环里每轮调用。
  *         关中断写入，避免 TIM7 中断读到"半新半旧"的时分秒。
  */
void Dsg_SetTime(uint8_t hour, uint8_t minute, uint8_t second)
{
  __disable_irq();
  dsg_dg[0] = (uint8_t)(hour   / 10U);
  dsg_dg[1] = (uint8_t)(hour   % 10U);
  dsg_dg[2] = (uint8_t)(minute / 10U);
  dsg_dg[3] = (uint8_t)(minute % 10U);
  dsg_dg[4] = (uint8_t)(second / 10U);
  dsg_dg[5] = (uint8_t)(second % 10U);
  __enable_irq();
}

/**
  * @brief  点亮一位数码管后指针后移；由 TIM7 的 1 ms 中断调用。
  *         6 位轮流点亮 => 约 166 Hz 刷新，无可见闪烁，且不阻塞主循环。
  */
void Dsg_ScanStep(void)
{
  uint8_t i    = dsg_scan;
  uint8_t d    = dsg_dg[i];
  uint8_t code;

  if (d > 9U) d = 0U;
  code = smgduan[d];
  if (dsg_dot[i] != 0U)
  {
    code &= 0x7FU;
  }
  *SEG_ADDR = ((uint16_t)smgwei[dsg_map[i]] << 8) | code;

  i++;
  if (i >= 6U) i = 0U;
  dsg_scan = i;
}
