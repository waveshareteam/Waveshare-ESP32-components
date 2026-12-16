# ESP LCD HX8394

[![Component Registry](https://components.espressif.com/components/waveshare/esp_lcd_hx8394/badge.svg)](https://components.espressif.com/components/waveshare/esp_lcd_hx8394)

Implementation of the HX8394 LCD controller with esp_lcd component.

| LCD controller | Communication interface | Component name |                                   Link to datasheet                                   |
| :------------: | :---------------------: | :------------: | :-----------------------------------------------------------------------------------: |
|     HX8394     |        MIPI-DSI         | esp_lcd_hx8394 | —— |

**Note**: MIPI-DSI interface only supports ESP-IDF v5.3 and above versions.

## Selecting the 720×1280 panel

V1 is the default. Run `idf.py menuconfig` and choose the setting for your project.

- **ESP32-P4-WIFI6-Touch-LCD-5, P4 Nano and P4 Platform** — Open
  `Component config → Board Support Package(ESP32-P4) → Display → HX8394 panel version`.
  On Nano and Platform, first select `Waveshare 5-DSI-TOUCH-A Display` under
  `Select LCD type`. Choose `V2 (65 MHz)` for a V2 panel.
- **Standalone driver** — Open `Component config → ESP LCD HX8394 configuration`
  and enable `Use HX8394 V2 panel timing (65 MHz)` for V2.

| Panel | Pixel clock | HSYNC / HBP / HFP (pixels) | VSYNC / VBP / VFP (lines) | DSI per lane |
| --- | --- | --- | --- | --- |
| V1 | 58 MHz | 20 / 20 / 40 | 4 / 10 / 24 | 700 Mbps |
| V2 | 65 MHz | 10 / 30 / 80 | 6 / 12 / 6 | 800 Mbps |

The V2 timing targets 65 MHz / (840 × 1304) ≈ 59.34 Hz. Two lanes at 800 Mbps
allow for RGB888 at 65 MHz, which requires 780 Mbps per lane during active video.

Use `HX8394_PANEL_BUS_DSI_2CH_CONFIG()` with `HX8394_720_1280_PANEL_DPI_CONFIG(format)`
to apply both settings. The legacy `HX8394_720_1280_PANEL_30HZ_DPI_CONFIG(format)`
uses the same selection. If you bypass menuconfig with
`HX8394_720_1280_PANEL_V1_DPI_CONFIG(format)` or
`HX8394_720_1280_PANEL_V2_DPI_CONFIG(format)`, set `bus_config.lane_bit_rate_mbps`
to the matching value in the table before creating the bus.

## Board-specific I2C initialization

`ESP_LCD_HX8394_SKIP_I2C_INIT` defaults to `n`, so the driver preserves its
existing board-specific I2C setup, register writes, delays, and device cleanup.
Set it to `y` only when a board BSP owns that board-level I2C and power behavior.
The ESP32-P4-WIFI6-Touch-LCD-5 BSP enables the opt-out; standalone users retain
the backward-compatible default.

## Add to project

Packages from this repository are uploaded to [Espressif's component service](https://components.espressif.com/).
You can add them to your project via `idf.py add-dependency`, e.g.

```
    idf.py add-dependency "waveshare/esp_lcd_hx8394"
```

Alternatively, you can create `idf_component.yml`. More is in [Espressif's documentation](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/tools/idf-component-manager.html).

## Example use

```c
/**
 * Uncomment these line if use custom initialization commands.
 * The array should be declared as static const and positioned outside the function.
 */
// static const hx8394_lcd_init_cmd_t lcd_init_cmds[] = {
//  {cmd, { data }, data_size, delay_ms}
//  {0x11, (uint8_t []){0x00}, 120, 0},
//  {0x29, (uint8_t []){0x00},  20, 0},
//     ...
// };

    ESP_LOGI(TAG, "MIPI DSI PHY Powered on");
    esp_ldo_channel_handle_t ldo_mipi_phy = NULL;
    esp_ldo_channel_config_t ldo_mipi_phy_config = {
        .chan_id = 3,
        .voltage_mv = 2500,
    };
    ESP_ERROR_CHECK(esp_ldo_acquire_channel(&ldo_mipi_phy_config, &ldo_mipi_phy));

    ESP_LOGI(TAG, "Initialize MIPI DSI bus");
    esp_lcd_dsi_bus_handle_t mipi_dsi_bus = NULL;
    esp_lcd_dsi_bus_config_t bus_config = HX8394_PANEL_BUS_DSI_2CH_CONFIG();
    ESP_ERROR_CHECK(esp_lcd_new_dsi_bus(&bus_config, &mipi_dsi_bus));

    ESP_LOGI(TAG, "Install panel IO");
    esp_lcd_panel_io_handle_t mipi_dbi_io = NULL;
    esp_lcd_dbi_io_config_t dbi_config = HX8394_PANEL_IO_DBI_CONFIG();
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_dbi(mipi_dsi_bus, &dbi_config, &mipi_dbi_io));

    ESP_LOGI(TAG, "Install HX8394 panel driver");
    esp_lcd_panel_handle_t panel_handle = NULL;
    const esp_lcd_dpi_panel_config_t dpi_config = HX8394_720_1280_PANEL_DPI_CONFIG(EXAMPLE_MIPI_DPI_PX_FORMAT);
    hx8394_vendor_config_t vendor_config = {
        .mipi_config = {
            .dsi_bus = mipi_dsi_bus,
            .dpi_config = &dpi_config,
            .lane_num = 2,
        },
    };
    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = EXAMPLE_LCD_IO_RST,           // Set to -1 if not use
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,     // Implemented by LCD command `36h`
        .bits_per_pixel = EXAMPLE_LCD_BIT_PER_PIXEL,    // Implemented by LCD command `3Ah` (16/18/24)
        .vendor_config = &vendor_config,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_hx8394(mipi_dbi_io, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
```
