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
