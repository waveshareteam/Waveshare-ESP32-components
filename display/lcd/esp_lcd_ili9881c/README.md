# ESP LCD ILI9881C

[![Component Registry](https://components.espressif.com/components/waveshare/esp_lcd_ili9881c/badge.svg)](https://components.espressif.com/components/waveshare/esp_lcd_ili9881c)

Driver for the Waveshare 7-DSI-TOUCH-A and 5-DSI-TOUCH-B-V2 displays (720 × 1280).

| LCD controller | Communication interface | Component name | Link to datasheet |
| :------------: | :---------------------: | :------------: | :---------------: |
| ILI9881C       | MIPI DSI                | esp_lcd_ili9881c | [Specification](https://www.internetsomething.com/lcd/ILI9881C-3lane-mipi-gramless.pdf) |

## 5-DSI-TOUCH-B-V2 setup

Version 2.1.0 adds a 65 MHz pixel clock preset and a startup sequence for the
5-DSI-TOUCH-B-V2. The 7-DSI-TOUCH-A remains the default.

When using the driver directly, initialize the DPI configuration with
`ILI9881C_5_INCH_B_V2_DPI_CONFIG(pixel_format)`. In `ili9881c_vendor_config_t`,
point `mipi_config.dpi_config` to that configuration, set `mipi_config.lane_num`
to `2`, and set the optional `is_5_inch_b_v2` flag to `true`.

After `esp_lcd_new_panel_ili9881c()`, call `esp_lcd_panel_init()` directly.
With the flag enabled, initialization skips `init_cmds`, wakes the panel and
turns on the display. No panel reset or extra display-on call is needed.

| Timing | Sync pulse width | Back porch | Front porch |
| --- | --- | --- | --- |
| Horizontal (pixels) | 10 | 30 | 80 |
| Vertical (lines) | 6 | 12 | 6 |

## Add to project

Packages from this repository are uploaded to [Espressif's component service](https://components.espressif.com/).
You can add them to your project via `idf.py add-dependency`, e.g.

```
    idf.py add-dependency "waveshare/esp_lcd_ili9881c"
```

Alternatively, you can create `idf_component.yml`. More is in [Espressif's documentation](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/tools/idf-component-manager.html).

