/**
  ******************************************************************************
  * @file    dsg.h
  * @brief   6-digit common-anode LED display driver (FSMC Bank1 NE3)
  ******************************************************************************
  */
#ifndef __DSG_H
#define __DSG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void DsgShowTime(uint8_t hour, uint8_t minute, uint8_t second);

/* 非阻塞扫描（实验七修订版）：主循环只更新显示缓存，
 * 由 TIM7 的 1 ms 中断调用 Dsg_ScanStep() 逐位点亮，避免主循环被
 * DsgShowTime() 内部的 6 次 HAL_Delay(1) 阻塞。 */
void Dsg_SetTime(uint8_t hour, uint8_t minute, uint8_t second);
void Dsg_ScanStep(void);

#ifdef __cplusplus
}
#endif

#endif /* __DSG_H */
