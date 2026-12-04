# Waveshare 1.54-inch e-Paper (G)

[![Component Registry](https://components.espressif.com/components/waveshare/epaper_1in54g/badge.svg)](https://components.espressif.com/components/waveshare/epaper_1in54g)

This ESP-IDF driver supports blocking full refresh, solid-color clear, and deep sleep for the Waveshare 1.54-inch (G) black, white, yellow, and red panel.

| Display controller | Communication interface | Resolution | Component name | Link to datasheet |
| --- | --- | --- | --- | --- |
| JD79660AA | 4-wire SPI | 200 × 200 | `epaper_1in54g` | [Panel datasheet](https://files.waveshare.com/wiki/ESP32-S3-ePaper-1.54G/1.54inch_e-Paper_G.pdf) |

The manifest accepts ESP-IDF `>=5.5,<6.2`. Builds were verified on the 5.5 and 6.1 lines. Use ESP-IDF 6.1.x for ESP32-H4. The H4 preview in ESP-IDF v5.5.6 lacks a general-purpose SPI master.

## Add to project

Once version 0.1.0 is available in the ESP Component Registry, run the following command from your ESP-IDF project.

```sh
idf.py add-dependency "waveshare/epaper_1in54g==0.1.0"
```

In a local checkout, add the component directory to `EXTRA_COMPONENT_DIRS` before including ESP-IDF's `project.cmake`.

## Hardware connections

The application supplies panel power and initializes the SPI bus. Use the drive circuit specified in the datasheet or a compatible adapter for a bare FPC panel. Connect the grounds. The ESP32-S3-ePaper-1.54G board uses the following wiring.

| Signal | Host pin | Function |
| --- | --- | --- |
| SCLK | GPIO12 | SPI clock |
| SDI | GPIO13 | SPI MOSI |
| CS | GPIO11 | Active-low chip select |
| D/C | GPIO10 | Low for command, high for data |
| RESET | GPIO9 | Active-low reset |
| BUSY | GPIO8 | Low while the controller is busy |
| EPD power enable | GPIO6 | Low enables the board's panel supply |

[Waveshare board documentation](https://docs.waveshare.com/ESP32-S3-ePaper-1.54G) · [Waveshare GPIO setup](https://github.com/waveshareteam/ESP32-S3-ePaper-1.54G/blob/main/Example/Arduino_3.2.0/examples/08_E_paper_test/DEV_Config.cpp)

## Initialization code

Initialize the SPI host with DMA and a transfer size of at least `EPAPER_1IN54G_TRANSFER_BYTES` (1,000 bytes). The driver attaches a mode 0 device at up to 4 MHz. A dedicated bus can set MISO to `-1`. Enable panel power before initializing the controller.

```c
#include "epaper_1in54g.h"

const epaper_1in54g_config_t config = {
    .spi_host = SPI2_HOST,
    .cs_gpio = GPIO_NUM_11,
    .dc_gpio = GPIO_NUM_10,
    .reset_gpio = GPIO_NUM_9,
    .busy_gpio = GPIO_NUM_8,
};

epaper_1in54g_handle_t panel;
ESP_ERROR_CHECK(epaper_1in54g_new(&config, &panel));
ESP_ERROR_CHECK(epaper_1in54g_init(panel));
ESP_ERROR_CHECK(epaper_1in54g_clear(panel, EPAPER_1IN54G_WHITE));
ESP_ERROR_CHECK(epaper_1in54g_sleep(panel));
ESP_ERROR_CHECK(epaper_1in54g_del(panel));
```

Pass a 10,000-byte frame to `epaper_1in54g_refresh()`. Each row contains 50 bytes. Each byte packs four 2-bit pixels from most significant to least significant. Black, white, yellow and red are codes 0, 1, 2 and 3. For example, `0x1b` writes those four colors in that order.

Serialize calls on the handle. Full refresh takes about 20 seconds, and the configurable BUSY timeout defaults to 35 seconds per wait. Call `epaper_1in54g_init()` to wake the panel or recover after a transfer failure. [Waveshare full-refresh example](https://github.com/waveshareteam/ESP32-S3-ePaper-1.54G/blob/main/Example/Arduino_3.2.0/examples/08_E_paper_test/EPD_1in54g.cpp)

## Test application

[examples/basic](examples/basic) clears the panel, draws four quadrants with a white L in the black quadrant, then puts the panel to sleep. [test_apps](test_apps) builds the same source in the repository CI. Set custom wiring under **1.54-inch four-color e-paper wiring**. To build for the ESP32-S3-ePaper-1.54G with its on-board screen and USB Serial/JTAG logging, use a fresh sdkconfig with the board preset.

```sh
cd examples/basic
idf.py -D IDF_TARGET=esp32s3 -D SDKCONFIG_DEFAULTS=sdkconfig.board build
```
