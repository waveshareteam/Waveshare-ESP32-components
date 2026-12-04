# epaper_1in54

ESP-IDF C driver for the Waveshare 1.54-inch e-Paper Module V2 (SSD1681, 200 × 200, monochrome). It supports blocking normal and fast full-screen refresh, rectangular partial refresh, black or white clears, and controller deep sleep.

## Requirements

- ESP-IDF 5.5.x or 6.1.x and a target with a general-purpose SPI master. ESP32-H4 requires ESP-IDF 6.1.x because the H4 preview in ESP-IDF 5.5.6 omits the SPI master implementation.
- Four-wire, write-only SPI in mode 0. Set the bus transfer limit to at least `EPAPER_1IN54_TRANSFER_BYTES` (500 bytes). The driver registers its own active-low CS on the application-owned bus.
- Active-low RESET, active-high BUSY, and D/C. For a standalone module, connect DIN to MOSI and share ground with the host. Follow the module documentation for supply voltage.
- Module V2 and PCB V2 refer to different pieces of hardware. Select this driver for the monochrome SSD1681 panel.

## Install

Use the component directory in a local ESP-IDF project with `EXTRA_COMPONENT_DIRS`. After Registry publication, add `waveshare/epaper_1in54==0.2.1` using `idf.py add-dependency`.

## API

| Function | Purpose |
| --- | --- |
| `epaper_1in54_new` | Attach the panel to an initialized SPI bus and configure its control pins |
| `epaper_1in54_init` | Reset the controller and load its built-in full-refresh waveform |
| `epaper_1in54_display` | Refresh a 5,000-byte 1-bit frame |
| `epaper_1in54_display_fast` | Fast full-screen differential refresh from a 5,000-byte frame |
| `epaper_1in54_display_partial` | Refresh a byte-aligned rectangle from its packed pixel buffer |
| `epaper_1in54_clear` | Refresh to white or black |
| `epaper_1in54_sleep` | Put the controller into deep sleep |
| `epaper_1in54_del` | Free the panel and detach it from the application bus |

A row is 25 bytes, most significant bit first, with 1 for white and 0 for black. The default orientation maps buffer rows to SSD1681 RAM Y=199 through Y=0. Set config.mirror_y to true to map rows to RAM Y=0 through Y=199. Full, fast and partial refresh use the same orientation. Call APIs from task context, serialize operations on each handle, and use `init` after sleep or a transfer error. BUSY waits return `ESP_ERR_TIMEOUT` if the controller remains busy. The driver uses a small DMA-capable staging buffer so the frame can reside in ordinary application memory.

Fast refresh applies the panel's differential waveform to the entire frame. Partial refresh applies the same waveform to a rectangle. First complete a normal full refresh or clear to establish the reference image. Fast and partial refresh were tested on the board-mounted SSD1681 panel in the Waveshare ESP32-S3-ePaper-1.54 V2. Use the full frame's coordinate system. X and width must be multiples of eight, and the rectangle must fit within 200 × 200 pixels. Supply exactly (width / 8) × height bytes with no padding between rows. The driver updates the reference image after each successful partial refresh. Use a normal full refresh after about five consecutive fast or partial operations to reduce ghosting. [GooDisplay panel guidance](https://www.good-display.com/product/388.html)

## Basic example

From an ESP-IDF environment and an ASCII workspace path, open `examples/basic` and run:

```sh
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
```

For an external module, assign unused pins under **1.54-inch e-paper wiring**. For the Waveshare ESP32-S3-ePaper-1.54 with SSD1681 display, enable the onboard display preset. The preset enables vertical correction for the V2 board by default. The preset uses GPIO 6 (low enables panel power), 8 (BUSY), 9 (RESET), 10 (D/C), 11 (CS), 12 (SCLK) and 13 (MOSI). The example clears the screen, draws an asymmetric L-shaped test pattern, and puts the panel to sleep with the image visible. Enable **Demonstrate and time full, fast and partial refresh** to run the staged demo and print the elapsed time for each mode.

[Module guide](https://www.waveshare.com/wiki/1.54inch_e-Paper_Module_Manual) · [Panel datasheet](https://files.waveshare.com/wiki/common/1.54inch_e-paper_V2_Datasheet.pdf) · [Development board resources](https://docs.waveshare.com/ESP32-S3-ePaper-1.54/Resources-And-Documents)
