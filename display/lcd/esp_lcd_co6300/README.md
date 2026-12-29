# CO6300 LCD driver

This component provides `esp_lcd_new_panel_co6300()` for ESP-IDF applications.

| Target | Interfaces |
| --- | --- |
| ESP32-S3 | SPI, QSPI |
| ESP32-P4 | SPI, QSPI, MIPI DSI |

## Installation

With ESP-IDF 5.5.5 or later, run the following command in the project directory after the component is published.

```sh
idf.py add-dependency "waveshare/esp_lcd_co6300^1.0.0"
```

## SPI and QSPI

Initialize the SPI bus with `spi_bus_initialize()` and create the panel IO handle with
`esp_lcd_new_panel_io_spi()`. Use the matching pair of configuration macros.

| Interface | Bus configuration | Panel IO configuration |
| --- | --- | --- |
| SPI | `CO6300_PANEL_BUS_SPI_CONFIG(sclk, mosi, max_trans_sz)` | `CO6300_PANEL_IO_SPI_CONFIG(cs, dc, cb, cb_ctx)` |
| QSPI | `CO6300_PANEL_BUS_QSPI_CONFIG(sclk, d0, d1, d2, d3, max_trans_sz)` | `CO6300_PANEL_IO_QSPI_CONFIG(cs, cb, cb_ctx)` |

Pass the resulting IO handle and the board's reset GPIO to the following helper.
Set `quad` to true for QSPI. Use a negative reset GPIO for software reset.

```c
#include "esp_lcd_co6300.h"
#include "esp_lcd_panel_ops.h"

esp_lcd_panel_handle_t create_co6300(esp_lcd_panel_io_handle_t io, int reset_gpio, bool quad)
{
    co6300_vendor_config_t vendor = {
        .flags.use_qspi_interface = quad,
    };
    const esp_lcd_panel_dev_config_t config = {
        .reset_gpio_num = reset_gpio,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor,
    };
    esp_lcd_panel_handle_t panel = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_panel_co6300(io, &config, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    return panel;
}
```

## MIPI DSI on ESP32-P4

Power the DSI PHY according to the board design. Use `CO6300_PANEL_BUS_DSI_1CH_CONFIG()`
with `esp_lcd_new_dsi_bus()` and `CO6300_PANEL_IO_DBI_CONFIG()` with
`esp_lcd_new_panel_io_dbi()`. The preset uses one data lane at 320 Mbps.
For a 262 × 928 panel with matching timing, replace the SPI vendor configuration above
with the following configuration. Pass the DSI bus handle as `bus` instead of
the `quad` argument and use the DBI IO handle as `io`.

```c
#if ESP_IDF_VERSION_MAJOR >= 6
const esp_lcd_dpi_panel_config_t dpi = CO6300_262_928_PANEL_60HZ_DPI_CONFIG(LCD_COLOR_FMT_RGB565);
#else
const esp_lcd_dpi_panel_config_t dpi = CO6300_262_928_PANEL_60HZ_DPI_CONFIG(LCD_COLOR_PIXEL_FORMAT_RGB565);
#endif
co6300_vendor_config_t vendor = {
    .mipi_config = { .dsi_bus = bus, .dpi_config = &dpi },
    .flags.use_mipi_interface = 1,
};
```

The MIPI initialization sequence reads the panel ID using command `0x04`.
Check the timing and initialization sequence against the panel specification.
To override the built-in commands, set `vendor.init_cmds` and `vendor.init_cmds_size`
in the initializer. Use a static array of `co6300_lcd_init_cmd_t` and keep its
payloads valid for the lifetime of the panel. The size is a command count.

On ESP-IDF 6.x, if you enabled DMA2D, call `esp_lcd_dpi_panel_disable_dma2d(panel)`
before calling `esp_lcd_panel_del(panel)`.
If the DPI driver refuses deletion, CO6300 returns the error and retains the
reset pin and private state. Resolve the error and retry with the same handle.

## Tests

From `test_apps`, run `idf.py set-target esp32p4 build` or
`idf.py set-target esp32s3 build`. The test compiles the public configuration
macros without communicating with a display. On either target, run
`idf.py flash monitor`. The mock IO accepts both window commands, rejects
the first pixel transfer with `ESP_ERR_NO_MEM`, and accepts the retry.
Look for both `SPI pixel transfer retry passed` and `QSPI pixel transfer retry passed`.

On ESP32-P4, run `idf.py flash monitor` to exercise the deletion path. The test
executable replaces the DPI factory with a stub that rejects the first deletion
with `ESP_ERR_INVALID_STATE` and accepts the second. The first deletion error
is expected. Look for `DPI delete retry passed` after the retry. This test
does not enable real DMA2D hardware or require a connected display.

The P4 test also checks that the DSI preset leaves `phy_clk_src` at zero so
ESP-IDF can select the reference clock for the configured silicon revision.
To verify bus startup on a rev3.x board, first ensure the DSI PHY supply is
powered. In `idf.py menuconfig`, select the matching minimum chip revision
and enable `CO6300_TEST_DSI_BUS`. Run `idf.py build flash monitor` and check
for `DSI bus startup passed`. This optional test creates and deletes the
real DSI bus without initializing a display.
