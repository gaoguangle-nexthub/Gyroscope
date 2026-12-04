/**
  ******************************************************************************
  * @file    flash_run_marker.h
  * @brief   One-shot boot request stored in the STM32F1 backup domain.
  ******************************************************************************
  */

#ifndef FLASH_RUN_MARKER_H
#define FLASH_RUN_MARKER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#define FLASH_RUN_MARKER_MAGIC_1  0x5A5AU
#define FLASH_RUN_MARKER_MAGIC_2  0xA5A5U
#define FLASH_RUN_MARKER_RAM_1    0x5A5A5A5AUL
#define FLASH_RUN_MARKER_RAM_2    0xA5A5A5A5UL

/**
 * @brief Consume the programming-triggered one-shot run request.
 *
 * The marker is valid only when both complementary backup registers match.
 * A valid marker is cleared before returning.  Any incomplete marker is also
 * cleared so that a later reset cannot turn a partial write into a request.
 */
bool FlashRunMarker_Consume(void);

/** @brief Clear both marker words and disable backup-domain writes. */
void FlashRunMarker_Clear(void);

#ifdef __cplusplus
}
#endif

#endif /* FLASH_RUN_MARKER_H */
