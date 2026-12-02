/**
  ******************************************************************************
  * @file    lcd.h
  * @brief   Minimal ILI9341 TFT LCD driver (FSMC Bank1 NE4, RS = A6)
  ******************************************************************************
  */
#ifndef __LCD_H
#define __LCD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LCD_WIDTH   320
#define LCD_HEIGHT  240

/* RGB565 colours */
#define LCD_BLACK    0x0000
#define LCD_WHITE    0xFFFF
#define LCD_RED      0xF800
#define LCD_GREEN    0x07E0
#define LCD_BLUE     0x001F
#define LCD_YELLOW   0xFFE0
#define LCD_CYAN     0x07FF
#define LCD_MAGENTA  0xF81F
#define LCD_GRAY     0x8410
#define LCD_ORANGE   0xFC00

void LCD_Init(void);
void LCD_Clear(uint16_t color);
void LCD_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void LCD_ShowChar(uint16_t x, uint16_t y, char ch,
                  uint16_t fc, uint16_t bc, uint8_t size);
void LCD_ShowString(uint16_t x, uint16_t y, const char *str,
                    uint16_t fc, uint16_t bc, uint8_t size);

#ifdef __cplusplus
}
#endif

#endif /* __LCD_H */
