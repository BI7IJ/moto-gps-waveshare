#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "lvgl.h"
#include "moto_nav_ui.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
  MOTO_DISPLAY_WIDTH = MOTO_UI_CANVAS_WIDTH,
  MOTO_DISPLAY_HEIGHT = MOTO_UI_CANVAS_HEIGHT,
  MOTO_DISPLAY_BITS_PER_PIXEL = 16,
};

/**
 * Initialize only board/platform facilities required by the shared UI.
 *
 * A real implementation must:
 * - initialize LVGL exactly once;
 * - create one display matching MOTO_UI_CANVAS_WIDTH x
 *   MOTO_UI_CANVAS_HEIGHT using LV_COLOR_FORMAT_RGB565;
 * - attach the physical panel flush callback and compatible draw buffers;
 * - provide LVGL's millisecond tick;
 * - run lv_timer_handler from one board-owned FreeRTOS task; and
 * - serialize all other LVGL access through board_port_lock/unlock.
 *
 * It must not contain route parsing, navigation, rerouting, or UI layout logic.
 */
esp_err_t board_port_init(void);

/** Return the initialized LVGL display, or NULL before successful init. */
lv_display_t *board_port_get_display(void);

/**
 * Reveal the AMOLED after the caller has drawn the first intentional frame.
 * board_port_init keeps the panel dark so the LVGL default white screen can
 * never appear between panel reset and the boot animation.
 */
esp_err_t board_port_reveal_display(void);

/**
 * Lock LVGL for calls made outside the board-owned LVGL task.
 * timeout_ms == UINT32_MAX means wait indefinitely.
 */
bool board_port_lock(uint32_t timeout_ms);

/** Release a lock previously acquired with board_port_lock. */
void board_port_unlock(void);

/** GPIO3/SYS_OUT is high while the case PWR key is physically held. */
bool board_port_power_button_pressed(void);

/** GPIO0/BOOT is low while the case BOOT key is physically held. */
bool board_port_boot_button_pressed(void);

/**
 * True when a panel flush has been in flight for more than three seconds.
 *
 * The QSPI driver can wedge itself on a DMA error: esp_lcd then fails every
 * later transfer and LVGL waits for a flush-ready callback that never comes,
 * so the screen simply stops updating while the rest of the firmware keeps
 * running. Safe to call without board_port_lock from any task.
 */
bool board_port_display_wedged(void);

/**
 * Request AXP2101 software power-off. Keep a deep-sleep fallback in the caller
 * for the USB-powered case until all three supply combinations are bench-tested.
 */
esp_err_t board_port_power_off(void);

#ifdef __cplusplus
}
#endif
