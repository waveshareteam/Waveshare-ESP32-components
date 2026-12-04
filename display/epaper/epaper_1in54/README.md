# Waveshare 1.54-inch e-Paper Module V2

[![Component Registry](https://components.espressif.com/components/waveshare/epaper_1in54/badge.svg)](https://components.espressif.com/components/waveshare/epaper_1in54)

This ESP-IDF driver supports normal and fast full refresh, rectangular partial refresh, black or white clears, and deep sleep for the monochrome Waveshare 1.54-inch V2 panel.

| Display controller | Communication interface | Resolution | Component name | Link to datasheet |
| --- | --- | --- | --- | --- |
| SSD1681 | 4-wire SPI | 200 × 200 | `epaper_1in54` | [Panel datasheet](https://files.waveshare.com/wiki/common/1.54inch_e-paper_V2_Datasheet.pdf) |

The manifest accepts ESP-IDF `>=5.5,<6.2`. Builds were verified on the 5.5 and 6.1 lines. Use ESP-IDF 6.1.x for ESP32-H4. The H4 preview in ESP-IDF v5.5.6 lacks a general-purpose SPI master.

## Add to project

Once version 0.2.1 is available in the ESP Component Registry, run the following command from your ESP-IDF project.

```sh
idf.py add-dependency "waveshare/epaper_1in54==0.2.1"
```

In a local checkout, add the component directory to `EXTRA_COMPONENT_DIRS` before including ESP-IDF's `project.cmake`.

## Hardware connections

Follow the module's power and logic-level requirements and connect the grounds. For a bare FPC panel, use the drive circuit specified in its datasheet or a compatible adapter. The ESP32-S3-ePaper-1.54 V2 board uses the following wiring.

| Signal | Host pin | Function |
| --- | --- | --- |
| SCLK | GPIO12 | SPI clock |
| DIN | GPIO13 | SPI MOSI |
| CS | GPIO11 | Active-low chip select |
| D/C | GPIO10 | Low for command, high for data |
| RESET | GPIO9 | Active-low reset |
| BUSY | GPIO8 | High while the controller is busy |
| EPD power enable | GPIO6 | Low enables the board's panel supply |

The driver is for the monochrome SSD1681 panel. A module's V2 refers to its panel revision, while the board's V2 refers to its PCB revision. [Waveshare module guide](https://www.waveshare.com/wiki/1.54inch_e-Paper_Module_Manual) · [Development board resources](https://docs.waveshare.com/ESP32-S3-ePaper-1.54/Resources-And-Documents)

## Initialization code

Enable panel power and initialize the application-owned SPI bus with DMA and a transfer size of at least `EPAPER_1IN54_TRANSFER_BYTES` (500 bytes). The driver adds a mode 0 SPI device. The example uses the board's V2 orientation.

```c
#include "epaper_1in54.h"

const epaper_1in54_config_t config = {
    .spi_host = SPI2_HOST,
    .cs_gpio = GPIO_NUM_11,
    .dc_gpio = GPIO_NUM_10,
    .reset_gpio = GPIO_NUM_9,
    .busy_gpio = GPIO_NUM_8,
    .mirror_y = true,
};

epaper_1in54_handle_t panel;
ESP_ERROR_CHECK(epaper_1in54_new(&config, &panel));
ESP_ERROR_CHECK(epaper_1in54_init(panel));
ESP_ERROR_CHECK(epaper_1in54_clear(panel, true));
ESP_ERROR_CHECK(epaper_1in54_sleep(panel));
ESP_ERROR_CHECK(epaper_1in54_del(panel));
```

Pass a 5,000-byte frame to `epaper_1in54_display()`. Each row contains 25 bytes, MSB first, with 1 for white and 0 for black. The default orientation maps buffer rows to SSD1681 RAM Y=199 through Y=0. Set `mirror_y` to `true` for Y=0 through Y=199. Full, fast and partial refresh share this orientation. Serialize calls on the handle from task context. Call `epaper_1in54_init()` after sleep or a transfer error.

## Fast and partial refresh

Complete a normal full refresh or clear before calling `epaper_1in54_display_fast()` or `epaper_1in54_display_partial()`. For partial refresh, use full-frame coordinates, align X and width to multiples of eight, and supply exactly `(width / 8) * height` bytes. The driver synchronizes the reference image on success. Use a full refresh after about five consecutive fast or partial updates to reduce ghosting. Fast and partial refresh were tested on an ESP32-S3-ePaper-1.54 V2. [GooDisplay panel guidance](https://www.good-display.com/product/388.html)

## Test application

Open [examples/basic](examples/basic) to run the display demo. Set the pins or enable the board preset under **1.54-inch e-paper wiring** in `menuconfig`. The V2 board preset enables vertical correction by default. Enable **Demonstrate and time full, fast and partial refresh** to run the timed sequence. The repository's [test_apps](test_apps) entry builds the same example with the timed sequence enabled.

```sh
cd examples/basic
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
```
