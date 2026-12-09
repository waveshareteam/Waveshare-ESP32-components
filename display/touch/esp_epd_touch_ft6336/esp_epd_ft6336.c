// SPDX-License-Identifier: MIT

#include <stdlib.h>
#include "esp_epd_ft6336.h"
#include "sdkconfig.h"

#if !CONFIG_SOC_I2C_SUPPORTED
#error "esp_epd_FT6336 requires a target with ESP-IDF hardware I2C master support"
#endif

enum {
    FT6336_REG_TOUCH_STATUS = 0x02,
    FT6336_POINT_STRIDE = 6,
    FT6336_COORDINATE_BYTES = 4,
    FT6336_NIBBLE_MASK = 0x0f,
    FT6336_EVENT_TOUCH_DOWN = 0,
    FT6336_EVENT_CONTACT = 2,
    FT6336_INVALID_TOUCH_ID = 0x0f,
    FT6336_MAX_DIMENSION = 4096,
    FT6336_MAX_CLOCK_HZ = 400000,
};

struct esp_epd_ft6336 {
    i2c_master_dev_handle_t device;
    esp_epd_ft6336_config_t config;
};

esp_err_t esp_epd_ft6336_new(i2c_master_bus_handle_t bus, const esp_epd_ft6336_config_t *config,
                            esp_epd_ft6336_handle_t *out_touch)
{
    if (!out_touch) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_touch = NULL;
    if (!bus || !config || !config->width || !config->height ||
            config->width > FT6336_MAX_DIMENSION || config->height > FT6336_MAX_DIMENSION ||
            !config->scl_hz || config->scl_hz > FT6336_MAX_CLOCK_HZ || config->timeout_ms <= 0) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_epd_ft6336_handle_t touch = malloc(sizeof(*touch));
    if (!touch) {
        return ESP_ERR_NO_MEM;
    }
    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ESP_EPD_FT6336_I2C_ADDRESS,
        .scl_speed_hz = config->scl_hz,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &device_config, &touch->device);
    if (err != ESP_OK) {
        free(touch);
        return err;
    }

    touch->config = *config;
    *out_touch = touch;
    return ESP_OK;
}

static uint16_t transform_axis(uint16_t position, uint16_t size, bool mirror)
{
    const uint16_t last = size - 1;
    position = position > last ? last : position;
    return mirror ? last - position : position;
}

esp_err_t esp_epd_ft6336_read(esp_epd_ft6336_handle_t touch, esp_epd_ft6336_point_t *points,
                             uint8_t *count)
{
    if (!count) {
        return ESP_ERR_INVALID_ARG;
    }
    *count = 0;
    if (!touch || !points) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint8_t reg = FT6336_REG_TOUCH_STATUS;
    uint8_t frame[1 + (ESP_EPD_FT6336_MAX_POINTS - 1) * FT6336_POINT_STRIDE + FT6336_COORDINATE_BYTES];
    esp_err_t err = i2c_master_transmit_receive(touch->device, &reg, sizeof(reg), frame, sizeof(frame),
                                               touch->config.timeout_ms);
    if (err != ESP_OK) {
        return err;
    }

    const uint8_t reported = frame[0] & FT6336_NIBBLE_MASK;
    if (reported > ESP_EPD_FT6336_MAX_POINTS) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    const esp_epd_ft6336_config_t *config = &touch->config;
    /* A lift-up record can precede an active contact in the same frame. */
    for (uint8_t i = 0; i < ESP_EPD_FT6336_MAX_POINTS && *count < reported; ++i) {
        const uint8_t *point = &frame[1 + i * FT6336_POINT_STRIDE];
        const uint8_t event = point[0] >> 6;
        const uint8_t id = point[2] >> 4;
        if (id == FT6336_INVALID_TOUCH_ID ||
                (event != FT6336_EVENT_TOUCH_DOWN && event != FT6336_EVENT_CONTACT)) {
            continue;
        }
        const uint16_t x = ((point[0] & FT6336_NIBBLE_MASK) << 8) | point[1];
        const uint16_t y = ((point[2] & FT6336_NIBBLE_MASK) << 8) | point[3];
        points[*count] = (esp_epd_ft6336_point_t) {
            .x = transform_axis(config->swap_xy ? y : x, config->width, config->mirror_x),
            .y = transform_axis(config->swap_xy ? x : y, config->height, config->mirror_y),
            .id = id,
        };
        ++*count;
    }
    return ESP_OK;
}

esp_err_t esp_epd_ft6336_del(esp_epd_ft6336_handle_t touch)
{
    if (!touch) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = i2c_master_bus_rm_device(touch->device);
    if (err == ESP_OK) {
        free(touch);
    }
    return err;
}
