#include <inttypes.h>
#include <string.h>

#include "epaper_3in97.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *tag = "epaper_refresh";
static uint8_t frame[EPAPER_3IN97_FRAME_BYTES];
static uint8_t region[(224 / 8) * 128];

static void pause_to_observe(void)
{
    vTaskDelay(pdMS_TO_TICKS(6000));
}

void app_main(void)
{
    const spi_bus_config_t bus = {
        .mosi_io_num = CONFIG_EPD_MOSI_GPIO,
        .miso_io_num = -1,
        .sclk_io_num = CONFIG_EPD_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .max_transfer_sz = EPAPER_3IN97_TRANSFER_BYTES,
    };
    const epaper_3in97_config_t config = {
        .spi_host = SPI2_HOST,
        .cs_gpio = CONFIG_EPD_CS_GPIO,
        .dc_gpio = CONFIG_EPD_DC_GPIO,
        .reset_gpio = CONFIG_EPD_RESET_GPIO,
        .busy_gpio = CONFIG_EPD_BUSY_GPIO,
    };
    epaper_3in97_handle_t panel = NULL;
    ESP_ERROR_CHECK(spi_bus_initialize(config.spi_host, &bus, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(epaper_3in97_new(&config, &panel));
    ESP_ERROR_CHECK(epaper_3in97_init(panel));

    int64_t started = esp_timer_get_time();
    ESP_ERROR_CHECK(epaper_3in97_clear(panel, true));
    ESP_LOGI(tag, "Full refresh white in %" PRId64 " ms", (esp_timer_get_time() - started) / 1000);
    pause_to_observe();

    memset(frame, 0xff, sizeof(frame));
    for (size_t y = 0; y < EPAPER_3IN97_HEIGHT; ++y) {
        memset(frame + y * EPAPER_3IN97_ROW_BYTES, 0x00, 4);
        memset(frame + (y + 1) * EPAPER_3IN97_ROW_BYTES - 4, 0x00, 4);
    }
    started = esp_timer_get_time();
    ESP_ERROR_CHECK(epaper_3in97_display_fast(panel, frame, sizeof(frame)));
    ESP_LOGI(tag, "Fast refresh added two outer stripes in %" PRId64 " ms",
             (esp_timer_get_time() - started) / 1000);
    pause_to_observe();

    started = esp_timer_get_time();
    ESP_ERROR_CHECK(epaper_3in97_display_partial(panel, 288, 176, 224, 128, region, sizeof(region)));
    ESP_LOGI(tag, "Partial refresh painted the central rectangle in %" PRId64 " ms",
             (esp_timer_get_time() - started) / 1000);
    pause_to_observe();

    ESP_ERROR_CHECK(epaper_3in97_display_partial(panel, 56, 176, 224, 128, region, sizeof(region)));
    ESP_LOGI(tag, "Second window painted; the central rectangle should remain black");
    pause_to_observe();

    memset(region, 0xff, sizeof(region));
    ESP_ERROR_CHECK(epaper_3in97_display_partial(panel, 288, 176, 224, 128, region, sizeof(region)));
    ESP_LOGI(tag, "Central rectangle cleared; the second window should remain black");
    pause_to_observe();

    ESP_ERROR_CHECK(epaper_3in97_clear(panel, true));
    ESP_ERROR_CHECK(epaper_3in97_sleep(panel));
    ESP_ERROR_CHECK(epaper_3in97_del(panel));
    ESP_ERROR_CHECK(spi_bus_free(config.spi_host));
    ESP_LOGI(tag, "Full refresh after partial succeeded; panel asleep");
}
