// SPDX-License-Identifier: MIT

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ESP_EPD_FT6336_I2C_ADDRESS 0x38
#define ESP_EPD_FT6336_MAX_POINTS 2

typedef struct esp_epd_ft6336 *esp_epd_ft6336_handle_t;

typedef struct {
    uint16_t width;       /**< Output width in pixels, 1–4096. */
    uint16_t height;      /**< Output height in pixels, 1–4096. */
    uint32_t scl_hz;      /**< I2C clock frequency, up to 400 kHz. */
    int timeout_ms;       /**< Positive I2C transfer timeout in milliseconds. */
    bool swap_xy;         /**< Exchange raw X and Y before clamping. */
    bool mirror_x;        /**< Mirror the clamped output X coordinate. */
    bool mirror_y;        /**< Mirror the clamped output Y coordinate. */
} esp_epd_ft6336_config_t;

#define ESP_EPD_FT6336_CONFIG_DEFAULT(panel_width, panel_height) { \
    .width = (panel_width), .height = (panel_height), .scl_hz = 400000, .timeout_ms = 50, \
    .swap_xy = false, .mirror_x = false, .mirror_y = false, \
}

typedef struct {
    uint16_t x;
    uint16_t y;
    uint8_t id;           /**< Controller-assigned contact ID. */
} esp_epd_ft6336_point_t;

/**
 * @brief Attach the FT6336 device to an existing synchronous I2C master bus.
 *
 * The caller supplies power and reset as required by the panel and keeps the
 * bus alive until the touch handle is deleted. This call does not probe the
 * device. On failure, a supplied out_touch is set to NULL.
 */
esp_err_t esp_epd_ft6336_new(i2c_master_bus_handle_t bus, const esp_epd_ft6336_config_t *config,
                            esp_epd_ft6336_handle_t *out_touch);

/**
 * @brief Read up to two active contacts in one I2C transaction.
 *
 * points must have room for ESP_EPD_FT6336_MAX_POINTS entries. On success,
 * count gives the number of valid entries, including zero when released.
 * I2C errors propagate to the caller and an invalid frame count returns
 * ESP_ERR_INVALID_RESPONSE. When count is supplied it is zero on failure.
 * Call in task context. Coordinate output ranges are [0, width-1] and
 * [0, height-1].
 */
esp_err_t esp_epd_ft6336_read(esp_epd_ft6336_handle_t touch, esp_epd_ft6336_point_t *points,
                             uint8_t *count);

/**
 * @brief Remove the I2C device and release the touch handle.
 *
 * Stop and synchronize readers before deletion. The bus remains owned by the
 * caller. If device removal fails, the handle remains valid for retry.
 */
esp_err_t esp_epd_ft6336_del(esp_epd_ft6336_handle_t touch);

#ifdef __cplusplus
}
#endif
