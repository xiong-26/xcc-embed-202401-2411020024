/**
  ******************************************************************************
  * @file    lcd.c
  * @brief   Minimal ILI9341 TFT LCD driver
  *
  *          The LCD is mapped to FSMC Bank1.NE4 (0x6C00 0000), 16-bit bus,
  *          RS connected to FSMC_A6:
  *            command  -> 0x6C00_007E  (A6 = 0)
  *            data     -> 0x6C00_0080  (A6 = 1)
  *
  *          Only English/ASCII text (8x16 font, optional integer scaling)
  *          is supported, which is enough to display the clock and hints.
  ******************************************************************************
  */

#include "lcd.h"
#include "main.h"
#include "lcdfont.h"

/* Display orientation / colour order of the MADCTL (0x36) command.
 * 0x28 : landscape, BGR   |  0x48 : landscape, BGR (mirror)  |  0xE8 : portrait */
#ifndef LCD_MADCTL
#define LCD_MADCTL   0x28
#endif

#define LCD_REG   (*(volatile uint16_t *)0x6C00007EUL)
#define LCD_RAM   (*(volatile uint16_t *)0x6C000080UL)

/* ---- low level access ---------------------------------------------------- */
static void LCD_WR_REG(uint16_t reg)
{
  LCD_REG = reg;
}

static void LCD_WR_DATA(uint16_t data)
{
  LCD_RAM = data;
}

/**
  * @brief  Set the display window and prepare for GRAM writing.
  */
static void LCD_Address_Set(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
  LCD_WR_REG(0x2A);                 /* column address set */
  LCD_WR_DATA(x1 >> 8);
  LCD_WR_DATA(x1 & 0xFF);
  LCD_WR_DATA(x2 >> 8);
  LCD_WR_DATA(x2 & 0xFF);

  LCD_WR_REG(0x2B);                 /* page address set */
  LCD_WR_DATA(y1 >> 8);
  LCD_WR_DATA(y1 & 0xFF);
  LCD_WR_DATA(y2 >> 8);
  LCD_WR_DATA(y2 & 0xFF);

  LCD_WR_REG(0x2C);                 /* memory write */
}

/* ---- initialisation ------------------------------------------------------ */
typedef struct
{
  uint16_t cmd;
  uint8_t  len;
  uint8_t  dat[15];
} lcd_cmd_t;

static const lcd_cmd_t LCD_InitTable[] =
{
  {0xCF, 3, {0x00, 0xC1, 0x30}},
  {0xED, 4, {0x64, 0x03, 0x12, 0x81}},
  {0xE8, 3, {0x85, 0x10, 0x7A}},
  {0xCB, 5, {0x39, 0x2C, 0x00, 0x34, 0x02}},
  {0xF7, 1, {0x20}},
  {0xEA, 2, {0x00, 0x00}},
  {0xC0, 1, {0x23}},                /* power control 1     */
  {0xC1, 1, {0x10}},                /* power control 2     */
  {0xC5, 2, {0x3E, 0x28}},          /* VCOM control        */
  {0xC7, 1, {0x86}},
  {0x36, 1, {LCD_MADCTL}},          /* MADCTL: LCD_MADCTL macro */
  {0x3A, 1, {0x55}},                /* 16 bit/pixel        */
  {0xB1, 2, {0x00, 0x18}},
  {0xB6, 3, {0x08, 0x82, 0x27}},
  {0xF2, 1, {0x00}},
  {0x26, 1, {0x01}},
  {0xE0, 15, {0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E,
              0xF1, 0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00}},
  {0xE1, 15, {0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31,
              0xC1, 0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F}},
  {0x11, 0, {0}},                   /* sleep out           */
  {0x29, 0, {0}}                    /* display on          */
};

void LCD_Init(void)
{
  uint32_t i;
  uint8_t  j;

  for (i = 0; i < (sizeof(LCD_InitTable) / sizeof(LCD_InitTable[0])); i++)
  {
    LCD_WR_REG(LCD_InitTable[i].cmd);
    for (j = 0; j < LCD_InitTable[i].len; j++)
    {
      LCD_WR_DATA(LCD_InitTable[i].dat[j]);
    }
    if (LCD_InitTable[i].cmd == 0x11)
    {
      HAL_Delay(120);
    }
    else if (LCD_InitTable[i].cmd == 0x29)
    {
      HAL_Delay(20);
    }
  }
}

void LCD_Clear(uint16_t color)
{
  LCD_FillRect(0, 0, LCD_WIDTH, LCD_HEIGHT, color);
}

void LCD_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
  uint32_t n = (uint32_t)w * h;

  LCD_Address_Set(x, y, x + w - 1, y + h - 1);
  while (n--)
  {
    LCD_WR_DATA(color);
  }
}

/* ---- character / string display ------------------------------------------ */
void LCD_ShowChar(uint16_t x, uint16_t y, char ch,
                  uint16_t fc, uint16_t bc, uint8_t size)
{
  uint8_t  c = (uint8_t)ch;
  uint8_t  row, col, sx, sy;
  const uint8_t *p;

  if (size == 0)
  {
    size = 1;
  }
  if ((c < 0x20) || (c > 0x7E))
  {
    c = ' ';
  }
  p = LCD_Font8x16[c - 0x20];

  LCD_Address_Set(x, y, x + 8 * size - 1, y + 16 * size - 1);

  for (row = 0; row < 16; row++)
  {
    for (sy = 0; sy < size; sy++)
    {
      for (col = 0; col < 8; col++)
      {
        uint16_t color = ((p[row] & (0x80 >> col)) != 0) ? fc : bc;
        for (sx = 0; sx < size; sx++)
        {
          LCD_WR_DATA(color);
        }
      }
    }
  }
}

void LCD_ShowString(uint16_t x, uint16_t y, const char *str,
                    uint16_t fc, uint16_t bc, uint8_t size)
{
  if (size == 0)
  {
    size = 1;
  }
  while (*str != '\0')
  {
    LCD_ShowChar(x, y, *str, fc, bc, size);
    x += 8 * size;
    str++;
  }
}
