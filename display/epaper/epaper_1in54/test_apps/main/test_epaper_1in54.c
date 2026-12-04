#include <string.h>

#include "epaper_1in54.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static uint8_t frame[EPAPER_1IN54_FRAME_BYTES];

#if CONFIG_EPAPER_1IN54_EXAMPLE_REFRESH_MODES
static void demonstrate_refresh_modes(epaper_1in54_handle_t panel)
{
    enum { WINDOW_X = 72, WINDOW_Y = 56, WINDOW_W = 56, WINDOW_H = 56 };
    static uint8_t window[(WINDOW_W / 8) * WINDOW_H];
    const char *tag = "epaper_1in54";
    const TickType_t inspect = pdMS_TO_TICKS(7000);

    if (epaper_1in54_display_partial(panel, WINDOW_X, WINDOW_Y, WINDOW_W, WINDOW_H,
                                      window, sizeof(window)) != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(ESP_FAIL);
    }

    int64_t start = esp_timer_get_time();
    ESP_ERROR_CHECK(epaper_1in54_clear(panel, true));
    ESP_LOGI(tag, "FULL white: %lld ms", (long long)((esp_timer_get_time() - start) / 1000));
    vTaskDelay(pdMS_TO_TICKS(2000));

    memset(frame, 0xff, sizeof(frame));
    for (size_t y = 20; y < 180; ++y) {
        uint8_t *row = &frame[y * EPAPER_1IN54_ROW_BYTES];
        memset(&row[2], 0, 3);
        memset(&row[20], 0, 3);
    }
    start = esp_timer_get_time();
    ESP_ERROR_CHECK(epaper_1in54_display_fast(panel, frame, sizeof(frame)));
    ESP_LOGI(tag, "FAST side bars: %lld ms", (long long)((esp_timer_get_time() - start) / 1000));
    vTaskDelay(inspect);

    memset(window, 0, sizeof(window));
    start = esp_timer_get_time();
    ESP_ERROR_CHECK(epaper_1in54_display_partial(panel, WINDOW_X, WINDOW_Y, WINDOW_W, WINDOW_H,
                                                  window, sizeof(window)));
    ESP_LOGI(tag, "PARTIAL draw: %lld ms", (long long)((esp_timer_get_time() - start) / 1000));
    vTaskDelay(inspect);

    memset(window, 0xff, sizeof(window));
    start = esp_timer_get_time();
    ESP_ERROR_CHECK(epaper_1in54_display_partial(panel, WINDOW_X, WINDOW_Y, WINDOW_W, WINDOW_H,
                                                  window, sizeof(window)));
    ESP_LOGI(tag, "PARTIAL erase: %lld ms", (long long)((esp_timer_get_time() - start) / 1000));
    vTaskDelay(inspect);

    start = esp_timer_get_time();
    ESP_ERROR_CHECK(epaper_1in54_display(panel, frame, sizeof(frame)));
    ESP_LOGI(tag, "FULL after partial: %lld ms", (long long)((esp_timer_get_time() - start) / 1000));
}
#endif

void app_main(void)
{
#if CONFIG_EPAPER_1IN54_EXAMPLE_BOARD
    const gpio_num_t panel_power = GPIO_NUM_6;
    ESP_ERROR_CHECK(gpio_set_level(panel_power, 0));
    ESP_ERROR_CHECK(gpio_set_direction(panel_power, GPIO_MODE_OUTPUT));
    vTaskDelay(pdMS_TO_TICKS(20) + 1);
#endif

    const spi_bus_config_t bus = {
        .sclk_io_num = CONFIG_EPAPER_1IN54_EXAMPLE_SCLK,
        .mosi_io_num = CONFIG_EPAPER_1IN54_EXAMPLE_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = EPAPER_1IN54_TRANSFER_BYTES,
    };
    const epaper_1in54_config_t config = {
        .spi_host = SPI2_HOST,
        .cs_gpio = CONFIG_EPAPER_1IN54_EXAMPLE_CS,
        .dc_gpio = CONFIG_EPAPER_1IN54_EXAMPLE_DC,
        .reset_gpio = CONFIG_EPAPER_1IN54_EXAMPLE_RESET,
        .busy_gpio = CONFIG_EPAPER_1IN54_EXAMPLE_BUSY,
#if CONFIG_EPAPER_1IN54_EXAMPLE_MIRROR_Y
        .mirror_y = true,
#endif
    };
    ESP_ERROR_CHECK(spi_bus_initialize(config.spi_host, &bus, SPI_DMA_CH_AUTO));

    epaper_1in54_handle_t panel = NULL;
    ESP_ERROR_CHECK(epaper_1in54_new(&config, &panel));
    ESP_ERROR_CHECK(epaper_1in54_init(panel));
#if CONFIG_EPAPER_1IN54_EXAMPLE_REFRESH_MODES
    demonstrate_refresh_modes(panel);
#else
    ESP_ERROR_CHECK(epaper_1in54_clear(panel, true));
    vTaskDelay(pdMS_TO_TICKS(2000));

    memset(frame, 0xff, sizeof(frame));
    for (size_t y = 8; y < 80; ++y) {
        for (size_t x = 8; x < 136; ++x) {
            if (x < 32 || y < 32) {
                frame[y * EPAPER_1IN54_ROW_BYTES + x / 8] &= ~(0x80U >> (x % 8));
            }
        }
    }
    ESP_ERROR_CHECK(epaper_1in54_display(panel, frame, sizeof(frame)));
#endif
    ESP_ERROR_CHECK(epaper_1in54_sleep(panel));
    if (epaper_1in54_display(panel, frame, sizeof(frame)) != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(ESP_FAIL);
    }
    ESP_ERROR_CHECK(epaper_1in54_del(panel));
    ESP_ERROR_CHECK(spi_bus_free(config.spi_host));
#if CONFIG_EPAPER_1IN54_EXAMPLE_BOARD
    ESP_ERROR_CHECK(gpio_set_level(panel_power, 1));
#endif
    ESP_LOGI("epaper_1in54", "Refresh demo, panel sleep and release complete");
}
