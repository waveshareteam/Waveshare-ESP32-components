# ESP LCD ST7123

[简体中文](README_ZH.md)

This MIPI-DSI panel driver for the Waveshare ESP32-P4-Touch-LCD-6.25 is based on
version 1.0.2 of the board's Arduino P4DisplayTest driver. It requires ESP-IDF
5.5.5 or later. The application manages panel power and the backlight. Touch
input requires a separate driver.

## Add to project

Copy this directory into `components/esp_lcd_st7123` or use the published package
with `idf.py add-dependency "waveshare/esp_lcd_st7123^1.0.2"`. Include
`esp_lcd_st7123.h`. The [color bar test](test_apps/main/test_esp_lcd_st7123.c)
shows how to set up the DSI bus, DBI panel IO and power supply.

## Panel setup

Pass the board's existing synchronous I2C master bus in `i2c_bus`. If it is
`NULL`, the driver temporarily creates I2C0 on SDA GPIO7 and SCL GPIO8.
Use this fallback only when the port and pins are free. The driver never
deletes a bus supplied by the application.

```c
const esp_lcd_dpi_panel_config_t dpi = ST7123_1560_720_PANEL_60HZ_DPI_CONFIG_CF(LCD_COLOR_FMT_RGB565);
st7123_vendor_config_t vendor = {
    .mipi_config = {.dsi_bus = dsi_bus, .dpi_config = &dpi},
    .i2c_bus = i2c_bus,
};
const esp_lcd_panel_dev_config_t config = {
    .reset_gpio_num = 27,
    .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
    .bits_per_pixel = 16,
    .vendor_config = &vendor,
};
esp_lcd_panel_handle_t panel = NULL;
ESP_ERROR_CHECK(esp_lcd_new_panel_st7123(io, &config, &panel));
ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
```

Before creating the DPI panel, the driver probes the 7-bit address `0x45`.
Use a bus where that address is reserved for the display. An ACK triggers
four 100 kHz writes in order, `95=11`, `95=17`, `96=00` and `96=FF` (hex).
The driver waits 100 ms after the third write and 1000 ms after the last.
A missing device skips the writes and delays. Other I2C errors stop panel
creation and return an error.

The default 25 DSI commands come from `lcd_st7123_board_init_cmds()`. To
override them, set `init_cmds` to a static command array and `init_cmds_size`
to its element count. The board uses 720 × 1560 RGB565, a 78 MHz DPI clock and
two 1300 Mbps lanes. Back porch, pulse and front porch are 8/2/8 horizontally
and 16/2/206 vertically.

## Run the color bar test

Run these commands in `test_apps` for an ESP32-P4 rev. 3.1 board with
16 MB flash and PSRAM.

```sh
idf.py set-target esp32p4
idf.py build
idf.py -p PORT flash monitor
```

The test holds touch reset low, checks that I2C0 is still usable and counts
DPI refreshes for one second. UART0 reports the probe result, refresh count
and `PASS` when at least two frames complete. Check the screen for eight
vertical bars, from white on the left to black on the right.
