# ESP E-Paper Touch FT6336 Controller

[![Component Registry](https://components.espressif.com/components/waveshare/esp_epd_ft6336/badge.svg)](https://components.espressif.com/components/waveshare/esp_epd_ft6336)

This ESP-IDF driver reads up to two FT6336 touch contacts and their IDs in one I²C transaction. The application owns the I²C bus, panel power and reset. Poll from a task, or use the optional GPIO interrupt to wake the task.

| Touch controller | Communication interface | Component name | Link to datasheet |
| --- | --- | --- | --- |
| FT6336 | I²C | `esp_epd_ft6336` | [FocalTech FT6336U datasheet](https://files.waveshare.com/wiki/common/FT6336U_Datasheet.pdf) |

The manifest accepts ESP-IDF `>=5.5,<6.2`. Builds were verified on the 5.5 and 6.1 lines. Use ESP-IDF 6.1.x for ESP32-H4. The H4 preview in ESP-IDF v5.5.6 lacks a hardware I²C master.

## Add to project

Once version 0.1.0 is available in the ESP Component Registry, run the following command from your ESP-IDF project.

```sh
idf.py add-dependency "waveshare/esp_epd_ft6336==0.1.0"
```

In a local checkout, add the component directory to `EXTRA_COMPONENT_DIRS` before including ESP-IDF's `project.cmake`.

## Hardware connections

The touch controller uses the 7-bit address `0x38` and a default I²C clock of 400 kHz. Use suitable I²C pull-ups and a common ground. The Waveshare ESP32-S3-Touch-ePaper-1.54 V2 touch panel uses the following wiring.

| Signal | Host pin | Function |
| --- | --- | --- |
| SDA | GPIO47 | I²C data |
| SCL | GPIO48 | I²C clock |
| RESET | GPIO7 | Active-low reset |
| INT | GPIO21 | Optional touch interrupt |

[Waveshare touch example](https://docs.waveshare.net/ESP32-S3-ePaper-1.54/ESP-IDF/#13_ft6336_test) · [V2 wiring definitions](https://github.com/waveshareteam/ESP32-S3-ePaper-1.54/blob/main/02_Example/ESP-IDF/V2/13_FT6336_Test/main/user_config.h)

## Example use

Create the I²C master bus, power the panel and complete its reset sequence. The example attaches to that bus and reads one frame from a 200 × 200 touch panel.

```c
#include "esp_epd_ft6336.h"

const esp_epd_ft6336_config_t config = ESP_EPD_FT6336_CONFIG_DEFAULT(200, 200);
esp_epd_ft6336_handle_t touch;
ESP_ERROR_CHECK(esp_epd_ft6336_new(bus, &config, &touch));

esp_epd_ft6336_point_t points[ESP_EPD_FT6336_MAX_POINTS];
uint8_t count;
ESP_ERROR_CHECK(esp_epd_ft6336_read(touch, points, &count));

ESP_ERROR_CHECK(esp_epd_ft6336_del(touch));
```

Keep the handle open to read subsequent frames. On a successful read, `count` gives the number of valid entries in `points`. Zero indicates all contacts are released. Set the output width and height according to the orientation after `swap_xy`. The driver swaps, clamps and then mirrors coordinates. Stop readers and delete the touch device before freeing the I²C bus.

## Test application

Open [examples/basic](examples/basic) and set the pins and panel size under **FT6336 example** in `menuconfig`. The ESP32-S3 board preset selects the 1.54 V2 touch wiring. The example reports contact IDs, coordinates and releases on the serial console. The repository's [test_apps](test_apps) entry builds the same source and enables the V2 preset by default.

```sh
cd examples/basic
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
```
