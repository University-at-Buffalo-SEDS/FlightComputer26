/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32h5xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32h5xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "fcapi.h"
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
bool storage_ecc_fault(void); /* Bootloader/storage_internal_flash.c */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

volatile uint32_t g_hardfault_count __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_cfsr __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_hfsr __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_mmfar __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_bfar __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_stacked_lr __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_stacked_pc __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_stacked_xpsr __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_fault_stack __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_core_frame __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_exc_return __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_psplim __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_hardfault_msplim __attribute__((used, externally_visible)) = 0U;

static void __attribute__((__used__, __noinline__, __noreturn__))
hardfault_capture_and_halt(const uint32_t *fault_stack, uint32_t exc_return)
{
  const uint32_t *core_frame = fault_stack;

  /* Armv8-M places R0..xPSR first, with optional FP state above them.
   * EXC_RETURN bit 4 does not move the core frame by 18 words. */

  g_hardfault_count++;
  g_hardfault_cfsr = SCB->CFSR;
  g_hardfault_hfsr = SCB->HFSR;
  g_hardfault_mmfar = SCB->MMFAR;
  g_hardfault_bfar = SCB->BFAR;
  g_hardfault_fault_stack = (uint32_t)fault_stack;
  g_hardfault_core_frame = (uint32_t)core_frame;
  g_hardfault_exc_return = exc_return;
  g_hardfault_psplim = __get_PSPLIM();
  g_hardfault_msplim = __get_MSPLIM();
  g_hardfault_stacked_lr = core_frame[5];
  g_hardfault_stacked_pc = core_frame[6];
  g_hardfault_stacked_xpsr = core_frame[7];

  __disable_irq();
  for (;;)
  {
    blink(Green, false, 1);
    blink(Blue, false, 1);
  }
}

void reg_dump(unsigned int *sp, unsigned int lr)
{
  volatile conditional unsigned int cfsr = *((volatile unsigned int *)(0xE000ED28));
  volatile conditional unsigned int mmfar = *((volatile unsigned int *)(0xE000ED34));

  unsigned int psp_val    = __get_PSP();
  unsigned int psplim_val = __get_PSPLIM();
  unsigned int exc_ret = sp[5];

  unsigned int regs[3] = {psp_val, psplim_val, exc_ret};

  while (1)
  {
    for (int r = 0; r < 3; r++)
    {
      blink(Green, false, 3);

      for (int i = 31; i >= 0; i--)
      {
        blink(Blue, (regs[r] >> i) & 1, 1);
      }
    }

    blink(Green, false, 7);
  }
}

/* When dumping registers in release mode, change this
 * to HardFault_Handler and comment out CubeMX one. */

__attribute__((naked)) void DarkSouls_Handler(void)
{
  __asm volatile (
      "tst lr, #4                    \n"
      "ite eq                        \n"
      "mrseq r0, msp                 \n"
      "mrsne r0, psp                 \n"
      "ldr r1, [r0, #20]             \n" // LR
      "b reg_dump                    \n"
  );
}

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern FDCAN_HandleTypeDef hfdcan1;
extern SD_HandleTypeDef hsd1;
extern DMA_HandleTypeDef handle_GPDMA1_Channel1;
extern DMA_HandleTypeDef handle_GPDMA1_Channel0;
extern SPI_HandleTypeDef hspi1;
extern PCD_HandleTypeDef hpcd_USB_DRD_FS;
extern TIM_HandleTypeDef htim6;

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */
  /* A flash ECC double error in a persistent store read: the read counts the
   * quadword as damaged and the boot continues (the store repair drops it). */
  if (storage_ecc_fault()) return;
  /* Any other NMI while the IWDG is not running (cold start before
   * board_watchdog_start, or a --no-watchdog build): nothing would ever end
   * the blink loop below, so reset now. RCC->RSR still holds the reset flags
   * then. With the IWDG running (also after a failed configuration, or one
   * kept from an earlier IWDG reset) blink until it resets the board: an IWDG
   * reset, which the flight resume needs. */
  if ((IWDG->SR & IWDG_SR_ONF) == 0U) NVIC_SystemReset();
  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
    blink(Green, false, 6);
    blink(Blue, false, 6);
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
__attribute__((naked)) void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  __asm volatile (
      "mov r1, lr                    \n"
      /* Stack-overflow faults can prevent a complete exception frame. The
       * status and limit registers above remain useful even in that case. */
      "tst r1, #4                    \n"
      "ite eq                        \n"
      "mrseq r0, msp                 \n"
      "mrsne r0, psp                 \n"
      "b hardfault_capture_and_halt  \n"
  );
  /* USER CODE END HardFault_IRQn 0 */
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    blink(Green, false, 2);
    blink(Blue, false, 2);
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    blink(Green, false, 3);
    blink(Blue, false, 3);
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    blink(Green, false, 4);
    blink(Blue, false, 4);
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */
  blink(Green, false, 5);
  blink(Blue, false, 5);
  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/******************************************************************************/
/* STM32H5xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32h5xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles EXTI Line0 interrupt.
  */
void EXTI0_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI0_IRQn 0 */

  /* USER CODE END EXTI0_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GYRO_EXTI_1_Pin);
  /* USER CODE BEGIN EXTI0_IRQn 1 */

  /* USER CODE END EXTI0_IRQn 1 */
}

/**
  * @brief This function handles EXTI Line4 interrupt.
  */
void EXTI4_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI4_IRQn 0 */

  /* USER CODE END EXTI4_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(ACCL_EXTI_1_Pin);
  /* USER CODE BEGIN EXTI4_IRQn 1 */

  /* USER CODE END EXTI4_IRQn 1 */
}

/**
  * @brief This function handles EXTI Line7 interrupt.
  */
void EXTI7_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI7_IRQn 0 */

  /* USER CODE END EXTI7_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(BARO_EXTI_Pin);
  /* USER CODE BEGIN EXTI7_IRQn 1 */

  /* USER CODE END EXTI7_IRQn 1 */
}

/**
  * @brief This function handles GPDMA1 Channel 0 global interrupt.
  */
void GPDMA1_Channel0_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA1_Channel0_IRQn 0 */

  /* USER CODE END GPDMA1_Channel0_IRQn 0 */
  HAL_DMA_IRQHandler(&handle_GPDMA1_Channel0);
  /* USER CODE BEGIN GPDMA1_Channel0_IRQn 1 */

  /* USER CODE END GPDMA1_Channel0_IRQn 1 */
}

/**
  * @brief This function handles GPDMA1 Channel 1 global interrupt.
  */
void GPDMA1_Channel1_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA1_Channel1_IRQn 0 */

  /* USER CODE END GPDMA1_Channel1_IRQn 0 */
  HAL_DMA_IRQHandler(&handle_GPDMA1_Channel1);
  /* USER CODE BEGIN GPDMA1_Channel1_IRQn 1 */

  /* USER CODE END GPDMA1_Channel1_IRQn 1 */
}

/**
  * @brief This function handles FDCAN1 interrupt 0.
  */
void FDCAN1_IT0_IRQHandler(void)
{
  /* USER CODE BEGIN FDCAN1_IT0_IRQn 0 */

  /* USER CODE END FDCAN1_IT0_IRQn 0 */
  HAL_FDCAN_IRQHandler(&hfdcan1);
  /* USER CODE BEGIN FDCAN1_IT0_IRQn 1 */

  /* USER CODE END FDCAN1_IT0_IRQn 1 */
}

/**
  * @brief This function handles FDCAN1 interrupt 1.
  */
void FDCAN1_IT1_IRQHandler(void)
{
  /* USER CODE BEGIN FDCAN1_IT1_IRQn 0 */

  /* USER CODE END FDCAN1_IT1_IRQn 0 */
  HAL_FDCAN_IRQHandler(&hfdcan1);
  /* USER CODE BEGIN FDCAN1_IT1_IRQn 1 */

  /* USER CODE END FDCAN1_IT1_IRQn 1 */
}

/**
  * @brief This function handles TIM6 global interrupt.
  */
void TIM6_IRQHandler(void)
{
  /* USER CODE BEGIN TIM6_IRQn 0 */

  /* USER CODE END TIM6_IRQn 0 */
  HAL_TIM_IRQHandler(&htim6);
  /* USER CODE BEGIN TIM6_IRQn 1 */

  /* USER CODE END TIM6_IRQn 1 */
}

/**
  * @brief This function handles SPI1 global interrupt.
  */
void SPI1_IRQHandler(void)
{
  /* USER CODE BEGIN SPI1_IRQn 0 */

  /* USER CODE END SPI1_IRQn 0 */
  HAL_SPI_IRQHandler(&hspi1);
  /* USER CODE BEGIN SPI1_IRQn 1 */

  /* USER CODE END SPI1_IRQn 1 */
}

/**
  * @brief This function handles USB FS global interrupt.
  */
void USB_DRD_FS_IRQHandler(void)
{
  /* USER CODE BEGIN USB_DRD_FS_IRQn 0 */

#ifndef USB_ENUMERATES
  return;
#endif

  /* USER CODE END USB_DRD_FS_IRQn 0 */
  HAL_PCD_IRQHandler(&hpcd_USB_DRD_FS);
  /* USER CODE BEGIN USB_DRD_FS_IRQn 1 */

  /* USER CODE END USB_DRD_FS_IRQn 1 */
}

/**
  * @brief This function handles SDMMC1 global interrupt.
  */
void SDMMC1_IRQHandler(void)
{
  /* USER CODE BEGIN SDMMC1_IRQn 0 */

  /* USER CODE END SDMMC1_IRQn 0 */
  HAL_SD_IRQHandler(&hsd1);
  /* USER CODE BEGIN SDMMC1_IRQn 1 */

  /* USER CODE END SDMMC1_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
