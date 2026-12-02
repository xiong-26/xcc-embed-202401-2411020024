/**
  ******************************************************************************
  * @file    fsmc.c
  * @brief   FSMC bus configuration for the dual display terminal
  *
  *          Bank1.NE3 -> 0x6800 0000 : 6-digit common-anode LED (74HC573 latched)
  *          Bank1.NE4 -> 0x6C00 0000 : ILI9341 TFT LCD (RS = FSMC_A6)
  *
  *          Both devices share FSMC_D[15:0]; 16-bit data width, mode A,
  *          extended mode (separate read/write timing).
  *
  *          Note: FSMC_NBL0/NBL1 (PE0/PE1) are NOT configured here because
  *          PE0/PE1/PE2 are used as the EXTI key inputs in this project.
  *          Only 16-bit (half-word) accesses are performed, so the byte
  *          lane signals are not needed by the two display devices.
  ******************************************************************************
  */

#include "fsmc.h"
#include "main.h"

/* FSMC pin assignment (alternate function 12) */
static void FSMC_GPIO_Config(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_FSMC_CLK_ENABLE();

  GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull      = GPIO_NOPULL;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_FSMC;

  /* FSMC_D0..D3 = PD14, PD15, PD0, PD1 */
  GPIO_InitStruct.Pin = GPIO_PIN_14 | GPIO_PIN_15 | GPIO_PIN_0 | GPIO_PIN_1;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* FSMC_D13..D15 = PD8, PD9, PD10 ; FSMC_NOE = PD4 ; FSMC_NWE = PD5 */
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_4 | GPIO_PIN_5;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* FSMC_D4..D12 = PE7..PE15 */
  GPIO_InitStruct.Pin = GPIO_PIN_7  | GPIO_PIN_8  | GPIO_PIN_9  | GPIO_PIN_10 |
                        GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 |
                        GPIO_PIN_15;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* FSMC_A6 = PF12 (LCD register/data select) */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /* FSMC_NE3 = PG10 (LED chip select) ; FSMC_NE4 = PG12 (LCD chip select) */
  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_12;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);
}

/* Configure one NOR/SRAM bank of Bank1:
 *   BCR  : MBKEN=1, MTYP=00 (SRAM/LCD), MWID=01 (16-bit), WREN=1, EXTMOD=1
 *   BTR  : read timing  ADDSET=2, DATAST=30
 *   BWTR : write timing ADDSET=2, DATAST=30
 */
static void FSMC_Bank_Config(uint32_t btrIndex, uint32_t bwtrIndex)
{
  uint32_t bcr;
  uint32_t btr;

  bcr = (1UL << 0)   /* MBKEN : enable bank              */
      | (0UL << 2)   /* MTYP  : 00 = SRAM/LCD interface  */
      | (1UL << 4)   /* MWID  : 01 = 16-bit data bus     */
      | (1UL << 12)  /* WREN  : enable write operation   */
      | (1UL << 14); /* EXTMOD: separate read/write time */

  btr = (2UL << 0)   /* ADDSET : address setup time      */
      | (30UL << 8); /* DATAST : data setup time         */

  FSMC_Bank1->BTCR[btrIndex]      = bcr;
  FSMC_Bank1->BTCR[btrIndex + 1]  = btr;
  FSMC_Bank1E->BWTR[bwtrIndex]    = btr;
}

void FSMC_Init(void)
{
  FSMC_GPIO_Config();

  /* NE3 : BCR3/BTR3 = BTCR[4]/BTCR[5], BWTR[2]  (6-digit LED) */
  FSMC_Bank_Config(4, 2);

  /* NE4 : BCR4/BTR4 = BTCR[6]/BTCR[7], BWTR[3]  (TFT LCD) */
  FSMC_Bank_Config(6, 3);
}
