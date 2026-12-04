# epaper_1in54g

ESP-IDF driver for the Waveshare 1.54-inch (G) 200 × 200 e-paper panel with the JD79660AA controller. It supports blocking full refresh, solid-color clear and panel deep sleep over 4-wire SPI.

The driver is validated on ESP-IDF 5.5.x and 6.1.x on ESP32-family chips with a general-purpose SPI host and DMA. The component manifest allows ESP-IDF versions >=5.5 and <6.2. The ESP32-H4 preview target in 5.5.6 lacks this SDK driver. Use the 6.1 line for ESP32-H4.

## Install

Add the local directory to your project's `EXTRA_COMPONENT_DIRS` before loading `project.cmake`. For Registry installations, run `idf.py add-dependency "waveshare/epaper_1in54g==0.1.0"` once that version is published.

## Wiring and API

The caller supplies panel power and initializes the SPI bus in master mode with MOSI and SCLK, DMA enabled and `max_transfer_sz` of at least `EPAPER_1IN54G_TRANSFER_BYTES`. The panel leaves MISO unused, so a dedicated bus can set it to `-1`. Supply unique CS, D/C, RESET and BUSY GPIOs. The driver adds its own mode 0 SPI device at up to 4 MHz. BUSY is active low. Use the panel's prescribed driver circuit or an adapter for a bare FPC panel. [Panel datasheet](https://files.waveshare.com/wiki/ESP32-S3-ePaper-1.54G/1.54inch_e-Paper_G.pdf)

1. Create the handle with `epaper_1in54g_new()` and call `epaper_1in54g_init()` after panel power stabilizes.
2. Call `epaper_1in54g_refresh(panel, frame, EPAPER_1IN54G_FRAME_BYTES)` or `epaper_1in54g_clear(panel, color)`. The frame is 10,000 bytes in controller scan order, with 50 bytes per row. Each byte packs four 2-bit pixels from MSB to LSB. Black, white, yellow and red are codes 0, 1, 2 and 3. For example, `0x1b` writes those four colors in that order.
3. Call `epaper_1in54g_sleep()` after the last refresh. Use `epaper_1in54g_init()` to wake the panel or recover following an SPI error or BUSY timeout. Call `epaper_1in54g_del()` to release the device and its control GPIOs. The caller manages the bus and the power rail.

Serialize calls on each handle. A standard refresh takes about 20 seconds. Each BUSY wait defaults to 35 seconds and can be configured.

## Basic example

Open `examples/basic`, select the chip with `idf.py set-target`, and configure GPIOs under **1.54-inch four-color e-paper wiring**. The example clears the screen to white, draws a four-color pattern with a white L in the black quadrant, then sleeps the panel.

To use the ESP32-S3-ePaper-1.54G board, build with a fresh sdkconfig and pass `-D SDKCONFIG_DEFAULTS=sdkconfig.board`. The board preset uses GPIO6 for active-low panel power, and GPIO12/13/11/10/9/8 for SCLK/MOSI/CS/D/C/RESET/BUSY. Logs use USB Serial/JTAG. [Waveshare board documentation](https://docs.waveshare.com/ESP32-S3-ePaper-1.54G) · [Waveshare GPIO setup](https://github.com/waveshareteam/ESP32-S3-ePaper-1.54G/blob/main/Example/Arduino_3.2.0/examples/08_E_paper_test/DEV_Config.cpp)

## References

The initialization sequence is based on the panel datasheet and Waveshare's full-refresh example. [Waveshare example](https://github.com/waveshareteam/ESP32-S3-ePaper-1.54G/blob/main/Example/Arduino_3.2.0/examples/08_E_paper_test/EPD_1in54g.cpp)
