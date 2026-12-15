/* SPDX-License-Identifier: MIT */
#include "epaper_1in54g.h"

#include <inttypes.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "epaper_1in54g_demo";
static uint8_t frame[EPAPER_1IN54G_FRAME_BYTES];

static void draw_pattern(void)
{
    for (unsigned y = 0; y < EPAPER_1IN54G_HEIGHT; ++y) {
        for (unsigned byte = 0; byte < EPAPER_1IN54G_STRIDE; ++byte) {
            const unsigned x = byte * 4;
            epaper_1in54g_color_t color;
            if (y < 100) {
                color = x < 100 ? EPAPER_1IN54G_BLACK : EPAPER_1IN54G_WHITE;
            } else {
                color = x < 100 ? EPAPER_1IN54G_YELLOW : EPAPER_1IN54G_RED;
            }
            if ((y >= 12 && y < 60 && x >= 12 && x < 20) ||
                (y >= 52 && y < 60 && x >= 12 && x < 52)) {
                color = EPAPER_1IN54G_WHITE;
            }
            frame[y * EPAPER_1IN54G_STRIDE + byte] = (uint8_t)(color * 0x55);
        }
    }
}

static esp_err_t run_demo(epaper_1in54g_handle_t panel)
{
    esp_err_t result = epaper_1in54g_init(panel);
    if (result != ESP_OK) {
        return result;
    }
    ESP_LOGI(TAG, "Panel initialized");
    int64_t start = esp_timer_get_time();
    result = epaper_1in54g_clear(panel, EPAPER_1IN54G_WHITE);
    if (result != ESP_OK) {
        return result;
    }
    ESP_LOGI(TAG, "White clear completed in %" PRId64 " ms", (esp_timer_get_time() - start) / 1000);
    draw_pattern();
    start = esp_timer_get_time();
    result = epaper_1in54g_refresh(panel, frame, sizeof(frame));
    if (result != ESP_OK) {
        return result;
    }
    ESP_LOGI(TAG, "Four-color refresh completed in %" PRId64 " ms",
             (esp_timer_get_time() - start) / 1000);
    result = epaper_1in54g_sleep(panel);
    if (result == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(100) + 1);
        ESP_LOGI(TAG, "Panel entered deep sleep");
    }
    return result;
}

void app_main(void)
{
#if CONFIG_EPAPER_1IN54G_EXAMPLE_BOARD
    /* The board routes EPD3V3_EN through an active-low load switch. */
    const gpio_num_t power_gpio = GPIO_NUM_6;
    ESP_ERROR_CHECK(gpio_set_direction(power_gpio, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(power_gpio, 0));
    vTaskDelay(pdMS_TO_TICKS(100) + 1);
    ESP_LOGI(TAG, "Board panel power enabled");
#endif

    const spi_bus_config_t bus = {
        .mosi_io_num = CONFIG_EPAPER_1IN54G_EXAMPLE_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = CONFIG_EPAPER_1IN54G_EXAMPLE_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = EPAPER_1IN54G_TRANSFER_BYTES,
        .flags = SPICOMMON_BUSFLAG_MASTER,
    };
    const epaper_1in54g_config_t config = {
        .spi_host = SPI2_HOST,
        .cs_gpio = CONFIG_EPAPER_1IN54G_EXAMPLE_CS,
        .dc_gpio = CONFIG_EPAPER_1IN54G_EXAMPLE_DC,
        .reset_gpio = CONFIG_EPAPER_1IN54G_EXAMPLE_RESET,
        .busy_gpio = CONFIG_EPAPER_1IN54G_EXAMPLE_BUSY,
    };

    esp_err_t result = spi_bus_initialize(config.spi_host, &bus, SPI_DMA_CH_AUTO);
    if (result == ESP_OK) {
        epaper_1in54g_handle_t panel;
        result = epaper_1in54g_new(&config, &panel);
        if (result == ESP_OK) {
            result = run_demo(panel);
            ESP_ERROR_CHECK_WITHOUT_ABORT(epaper_1in54g_del(panel));
        }
        ESP_ERROR_CHECK_WITHOUT_ABORT(spi_bus_free(config.spi_host));
    }
#if CONFIG_EPAPER_1IN54G_EXAMPLE_BOARD
    ESP_ERROR_CHECK(gpio_set_level(power_gpio, 1));
#endif
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "Panel demo failed: %s", esp_err_to_name(result));
    } else {
        ESP_LOGI(TAG, "Panel demo complete");
    }
}
