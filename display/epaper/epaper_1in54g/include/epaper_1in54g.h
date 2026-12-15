/* SPDX-License-Identifier: MIT */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define EPAPER_1IN54G_WIDTH         200
#define EPAPER_1IN54G_HEIGHT        200
#define EPAPER_1IN54G_STRIDE        (EPAPER_1IN54G_WIDTH / 4)
#define EPAPER_1IN54G_FRAME_BYTES   (EPAPER_1IN54G_STRIDE * EPAPER_1IN54G_HEIGHT)
#define EPAPER_1IN54G_TRANSFER_BYTES 1000

typedef enum {
    EPAPER_1IN54G_BLACK = 0,
    EPAPER_1IN54G_WHITE = 1,
    EPAPER_1IN54G_YELLOW = 2,
    EPAPER_1IN54G_RED = 3,
} epaper_1in54g_color_t;

typedef struct epaper_1in54g *epaper_1in54g_handle_t;

typedef struct {
    spi_host_device_t spi_host; /**< Caller-initialized application SPI host. */
    gpio_num_t cs_gpio;
    gpio_num_t dc_gpio;
    gpio_num_t reset_gpio;
    gpio_num_t busy_gpio;        /**< JD79660AA BUSY is active low. */
    uint32_t spi_clock_hz;       /**< 0 selects 4 MHz. */
    uint32_t busy_timeout_ms;   /**< 0 selects 35 seconds per BUSY wait. */
} epaper_1in54g_config_t;

/**
 * Add an SPI device to the caller's initialized 4-wire, mode 0 bus.
 * Enable bus DMA and allow at least EPAPER_1IN54G_TRANSFER_BYTES per transfer.
 * The caller supplies panel power and serializes all calls on each handle.
 */
esp_err_t epaper_1in54g_new(const epaper_1in54g_config_t *config, epaper_1in54g_handle_t *out);

/** Hardware reset, load full-refresh settings and power on the controller. Also wakes it. */
esp_err_t epaper_1in54g_init(epaper_1in54g_handle_t panel);

/**
 * Blocking full refresh. Supply exactly EPAPER_1IN54G_FRAME_BYTES bytes in
 * panel scan order. Each byte holds four 2-bit pixels, first pixel in bits 7:6.
 * On an I/O error or BUSY timeout call epaper_1in54g_init() before retrying.
 */
esp_err_t epaper_1in54g_refresh(epaper_1in54g_handle_t panel, const uint8_t *frame, size_t size);

/** Blocking full refresh to a solid color. */
esp_err_t epaper_1in54g_clear(epaper_1in54g_handle_t panel, epaper_1in54g_color_t color);

/** Power off and enter deep sleep. Call epaper_1in54g_init() before the next refresh. */
esp_err_t epaper_1in54g_sleep(epaper_1in54g_handle_t panel);

/** Remove the SPI device and free driver resources. Call sleep first to power off the panel. */
esp_err_t epaper_1in54g_del(epaper_1in54g_handle_t panel);

#ifdef __cplusplus
}
#endif
