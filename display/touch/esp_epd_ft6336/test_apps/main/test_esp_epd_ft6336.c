// SPDX-License-Identifier: MIT

#include <inttypes.h>
#include "driver/gpio.h"
#include "esp_epd_ft6336.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "ft6336_example";

#if CONFIG_FT6336_EXAMPLE_WAVESHARE_V2
#define TOUCH_SDA 47
#define TOUCH_SCL 48
#define TOUCH_RST 7
#else
#define TOUCH_SDA CONFIG_FT6336_EXAMPLE_SDA
#define TOUCH_SCL CONFIG_FT6336_EXAMPLE_SCL
#define TOUCH_RST CONFIG_FT6336_EXAMPLE_RST
#endif

static void reset_touch(gpio_num_t pin)
{
    if (pin == GPIO_NUM_NC) {
        return;
    }
    ESP_ERROR_CHECK(GPIO_IS_VALID_OUTPUT_GPIO(pin) ? ESP_OK : ESP_ERR_INVALID_ARG);
    const gpio_config_t config = {
        .pin_bit_mask = UINT64_C(1) << pin,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&config));
    ESP_ERROR_CHECK(gpio_set_level(pin, 0));
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(gpio_set_level(pin, 1));
    vTaskDelay(pdMS_TO_TICKS(300) + 1);
}

void app_main(void)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = -1,
        .sda_io_num = TOUCH_SDA,
        .scl_io_num = TOUCH_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus));
    reset_touch(TOUCH_RST);

    const esp_epd_ft6336_config_t config = ESP_EPD_FT6336_CONFIG_DEFAULT(
        CONFIG_FT6336_EXAMPLE_WIDTH, CONFIG_FT6336_EXAMPLE_HEIGHT);
    esp_epd_ft6336_handle_t touch;
    ESP_ERROR_CHECK(esp_epd_ft6336_new(bus, &config, &touch));
    ESP_LOGI(TAG, "Touch polling on SDA=%d SCL=%d, address 0x%02x",
             TOUCH_SDA, TOUCH_SCL, ESP_EPD_FT6336_I2C_ADDRESS);

    bool pressed = false;
    while (true) {
        esp_epd_ft6336_point_t points[ESP_EPD_FT6336_MAX_POINTS];
        uint8_t count;
        esp_err_t err = esp_epd_ft6336_read(touch, points, &count);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Touch read failed: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        for (uint8_t i = 0; i < count; ++i) {
            ESP_LOGI(TAG, "id=%u x=%u y=%u", points[i].id, points[i].x, points[i].y);
        }
        if (pressed && count == 0) {
            ESP_LOGI(TAG, "Released");
        }
        pressed = count != 0;
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}
