#include <stdint.h>

#include "driver/spi_master.h"
#include "epaper_3in97.h"
#include "esp_log.h"
#include "sdkconfig.h"

static uint8_t frame[EPAPER_3IN97_FRAME_BYTES];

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

    ESP_ERROR_CHECK(spi_bus_initialize(config.spi_host, &bus, SPI_DMA_CH_AUTO));
    epaper_3in97_handle_t panel = NULL;
    ESP_ERROR_CHECK(epaper_3in97_new(&config, &panel));
    ESP_ERROR_CHECK(epaper_3in97_init(panel));

    for (size_t y = 0; y < EPAPER_3IN97_HEIGHT; ++y) {
        for (size_t x = 0; x < EPAPER_3IN97_ROW_BYTES; ++x) {
            frame[y * EPAPER_3IN97_ROW_BYTES + x] =
                ((y / 80 + x / 10) % 2 == 0) ? 0xff : 0x00;
        }
    }

    ESP_ERROR_CHECK(epaper_3in97_display(panel, frame, sizeof(frame)));
    ESP_ERROR_CHECK(epaper_3in97_sleep(panel));
    ESP_ERROR_CHECK(epaper_3in97_del(panel));
    ESP_ERROR_CHECK(spi_bus_free(config.spi_host));
    ESP_LOGI("epaper", "Test image displayed, panel asleep");
}
