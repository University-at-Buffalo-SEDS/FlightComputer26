/* Peripheral kernel-clock selection for the clocks this board configures.
 *
 * HAL_RCCEx_PeriphCLKConfig handles every peripheral clock of the H5 family
 * in one function. Its callers pass a different structure at each call site,
 * so link-time optimisation cannot drop the branches for peripherals the
 * board never configures, and the whole function (about 2.4 KB) stays in the
 * image. board_rcc_periph_clk_config does the same register writes, in the
 * same order, for the selections the CubeMX code uses (CKPER, SDMMC1, SPI1,
 * FDCAN, USB); any other selection bit returns HAL_ERROR, so its caller's
 * Error_Handler stops at once instead of a clock being left unconfigured.
 *
 * main.c and stm32h5xx_hal_msp.c name it through a define in their USER CODE
 * Includes blocks, which CubeMX regeneration keeps. tests/test_rcc_periph_clock.py
 * checks that the generated code asks only for supported selections. */
#ifndef BOARD_RCC_PERIPH_H
#define BOARD_RCC_PERIPH_H

#include "stm32h5xx_hal.h"

#define BOARD_RCC_PERIPHCLK_SUPPORTED \
  (RCC_PERIPHCLK_CKPER | RCC_PERIPHCLK_SDMMC1 | RCC_PERIPHCLK_SPI1 | \
   RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_USB)

HAL_StatusTypeDef board_rcc_periph_clk_config(const RCC_PeriphCLKInitTypeDef *pPeriphClkInit);

#endif /* BOARD_RCC_PERIPH_H */
