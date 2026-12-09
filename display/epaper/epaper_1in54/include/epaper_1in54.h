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

/* Waveshare V2 / SSD1681 monochrome framebuffer dimensions. */
#define EPAPER_1IN54_WIDTH          200
#define EPAPER_1IN54_HEIGHT         200
#define EPAPER_1IN54_ROW_BYTES      (EPAPER_1IN54_WIDTH / 8)
#define EPAPER_1IN54_FRAME_BYTES    (EPAPER_1IN54_ROW_BYTES * EPAPER_1IN54_HEIGHT)
#define EPAPER_1IN54_TRANSFER_BYTES 500

typedef struct epaper_1in54 *epaper_1in54_handle_t;

typedef struct {
    spi_host_device_t spi_host;   /**< Already initialized general-purpose SPI host. */
    gpio_num_t cs_gpio;            /**< Active-low chip select. */
    gpio_num_t dc_gpio;            /**< Low for commands, high for data. */
    gpio_num_t reset_gpio;         /**< Active-low reset. */
    gpio_num_t busy_gpio;          /**< High while the controller is busy. */
    int clock_hz;                 /**< Zero selects 4 MHz. Maximum is 5 MHz. */
    uint32_t busy_timeout_ms;     /**< Zero selects 10 seconds per operation. */
    bool mirror_y;                /**< Flip vertical output relative to the default panel mapping. */
} epaper_1in54_config_t;

/**
 * Attach to an application-owned SPI bus with at least EPAPER_1IN54_TRANSFER_BYTES
 * per transfer. The driver owns its SPI device and control pins until deletion.
 * Call from task context. Serialize all calls for a given handle.
 */
esp_err_t epaper_1in54_new(const epaper_1in54_config_t *config, epaper_1in54_handle_t *out_panel);

/** Reset and initialize the panel. Call after power-on, sleep or a transfer failure. */
esp_err_t epaper_1in54_init(epaper_1in54_handle_t panel);

/**
 * Perform a blocking monochrome full refresh. Pass exactly EPAPER_1IN54_FRAME_BYTES
 * in row order (25 bytes per row) using the configured orientation. The leftmost pixel is bit 7.
 * A set bit is white. The frame is read only and need not be DMA-capable.
 */
esp_err_t epaper_1in54_display(epaper_1in54_handle_t panel, const uint8_t *frame, size_t size);

/**
 * Perform a blocking differential refresh of the entire screen.
 * Use the same frame format as display. Complete a normal full refresh or clear
 * after init to establish a reference image.
 */
esp_err_t epaper_1in54_display_fast(epaper_1in54_handle_t panel, const uint8_t *frame, size_t size);

/**
 * Refresh a rectangle using the same row order and pixel polarity as display.
 * X and width must be multiples of 8. Pass exactly (width / 8) * height bytes.
 * Complete a normal full refresh or clear after init before calling this.
 * Call init and establish a new base image following a transfer error or sleep.
 */
esp_err_t epaper_1in54_display_partial(epaper_1in54_handle_t panel, uint16_t x, uint16_t y,
                                      uint16_t width, uint16_t height, const uint8_t *pixels, size_t size);

/** Perform a blocking monochrome full refresh to white (true) or black (false). */
esp_err_t epaper_1in54_clear(epaper_1in54_handle_t panel, bool white);

/** Enter controller deep sleep. Call init to wake it before the next refresh. */
esp_err_t epaper_1in54_sleep(epaper_1in54_handle_t panel);

/** Detach the SPI device and free the handle. Sleep first when the panel is active. */
esp_err_t epaper_1in54_del(epaper_1in54_handle_t panel);

#ifdef __cplusplus
}
#endif
