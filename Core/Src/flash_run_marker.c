/**
  ******************************************************************************
  * @file    flash_run_marker.c
  * @brief   One-shot boot request stored in BKP_DR1/BKP_DR2.
  ******************************************************************************
  */

#include "flash_run_marker.h"

#include "main.h"

_Static_assert(FLASH_RUN_MARKER_MAGIC_1 <= 0xFFFFU,
               "BKP_DR1 data is 16 bits");
_Static_assert(FLASH_RUN_MARKER_MAGIC_2 <= 0xFFFFU,
               "BKP_DR2 data is 16 bits");

/*
 * Compatibility marker used by Gyroscope_WFM's wireless-SWD flasher.
 * It is retained across a reset-halt/reset-run sequence but cleared by a
 * power cycle.  The backup-domain marker remains the primary mechanism used
 * by the VS Code/OpenOCD task.
 */
__attribute__((section(".noinit"), used))
volatile uint32_t g_mcu_run_request[2];

static void flash_run_marker_enable_writes(void)
{
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_RCC_BKP_CLK_ENABLE();
  SET_BIT(PWR->CR, PWR_CR_DBP);
  __DSB();
}

static void flash_run_marker_disable_writes(void)
{
  CLEAR_BIT(PWR->CR, PWR_CR_DBP);
  __DSB();
}

bool FlashRunMarker_Consume(void)
{
  bool ram_requested;
  bool requested;

  ram_requested =
      (g_mcu_run_request[0] == FLASH_RUN_MARKER_RAM_1) &&
      (g_mcu_run_request[1] == FLASH_RUN_MARKER_RAM_2);
  g_mcu_run_request[0] = 0U;
  g_mcu_run_request[1] = 0U;

  flash_run_marker_enable_writes();
  /*
   * STM32F103 implements only the low 16 data bits of BKP_DR1/BKP_DR2.
   * OpenOCD writes a 32-bit value, but the hardware retains 0x5A5A/0xA5A5.
   */
  requested = (BKP->DR1 == FLASH_RUN_MARKER_MAGIC_1) &&
              (BKP->DR2 == FLASH_RUN_MARKER_MAGIC_2);

  /* Consume even an invalid pair: it can only be a partial host write. */
  BKP->DR1 = 0U;
  BKP->DR2 = 0U;
  flash_run_marker_disable_writes();

  return requested || ram_requested;
}

void FlashRunMarker_Clear(void)
{
  flash_run_marker_enable_writes();
  BKP->DR1 = 0U;
  BKP->DR2 = 0U;
  flash_run_marker_disable_writes();
  g_mcu_run_request[0] = 0U;
  g_mcu_run_request[1] = 0U;
}
