#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Framebuffer dimensions used by the Waveshare reference driver. */
#define EPAPER_3IN97_WIDTH          800
#define EPAPER_3IN97_HEIGHT         480
#define EPAPER_3IN97_ROW_BYTES      (EPAPER_3IN97_WIDTH / 8)
#define EPAPER_3IN97_FRAME_BYTES    (EPAPER_3IN97_ROW_BYTES * EPAPER_3IN97_HEIGHT)
#define EPAPER_3IN97_TRANSFER_BYTES 1600

typedef struct epaper_3in97 *epaper_3in97_handle_t;

typedef struct {
    spi_host_device_t spi_host;   /**< Already initialized general-purpose SPI host. */
    gpio_num_t cs_gpio;            /**< Active-low chip select. */
    gpio_num_t dc_gpio;            /**< Low for commands, high for data. */
    gpio_num_t reset_gpio;         /**< Active-low reset. */
    gpio_num_t busy_gpio;          /**< High while the controller is busy. */
    int clock_hz;                 /**< Zero selects 4 MHz. Maximum is 10 MHz. */
    uint32_t busy_timeout_ms;     /**< Zero selects 10 seconds per operation. */
} epaper_3in97_config_t;

/**
 * Attach to an application-owned SPI bus with at least EPAPER_3IN97_TRANSFER_BYTES
 * per transfer. The driver owns its SPI device and control pins until deletion.
 * Call from task context. Serialize all calls for a given handle.
 */
esp_err_t epaper_3in97_new(const epaper_3in97_config_t *config, epaper_3in97_handle_t *out_panel);

/** Reset and initialize the panel. Call after power-on, sleep or a transfer failure. */
esp_err_t epaper_3in97_init(epaper_3in97_handle_t panel);

/**
 * Perform a blocking monochrome full refresh. Pass exactly EPAPER_3IN97_FRAME_BYTES
 * in native row order (100 bytes per row). The leftmost pixel is bit 7.
 * A set bit is white. The frame is read only and need not be DMA-capable.
 */
esp_err_t epaper_3in97_display(epaper_3in97_handle_t panel, const uint8_t *frame, size_t size);

/** Perform a blocking fast full-screen refresh using the same frame format as display. */
esp_err_t epaper_3in97_display_fast(epaper_3in97_handle_t panel, const uint8_t *frame, size_t size);

/**
 * Refresh a rectangle in SSD1677 RAM coordinates with X and Y increasing, as in
 * the Waveshare partial-refresh example. X and width must be multiples of 8.
 * Pass exactly (width / 8) * height packed bytes, with bit 7 first and 1 for white.
 * Complete a full refresh, fast refresh or clear after init before calling this.
 * Full refresh and clear can also be used to reduce ghosting after repeated partial updates.
 */
esp_err_t epaper_3in97_display_partial(epaper_3in97_handle_t panel, uint16_t x, uint16_t y,
                                      uint16_t width, uint16_t height, const uint8_t *pixels, size_t size);

/** Perform a blocking monochrome full refresh to white (true) or black (false). */
esp_err_t epaper_3in97_clear(epaper_3in97_handle_t panel, bool white);

/** Enter controller deep sleep. Call init to wake it before the next refresh. */
esp_err_t epaper_3in97_sleep(epaper_3in97_handle_t panel);

/** Detach the SPI device and free the handle. Sleep first when the panel is active. */
esp_err_t epaper_3in97_del(epaper_3in97_handle_t panel);

#ifdef __cplusplus
}
#endif
