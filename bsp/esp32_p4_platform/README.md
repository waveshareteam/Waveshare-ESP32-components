# BSP: Waveshare ESP32-P4-PLATFORM

[![Component Registry](https://components.espressif.com/components/waveshare/esp32_p4_platform/badge.svg)](https://components.espressif.com/components/waveshare/esp32_p4_platform)

This is a component library specifically designed for the Waveshare ESP32-P4 series development board, aimed at addressing display screen driving issues.
| BSP Version |
| :---------: |
|    2.2.0    |

BSP 2.2.0 adds display and touch support for the Waveshare 5-DSI-TOUCH-B-V2
with the ILI9881C controller. Both were tested on the ESP32-P4-NANO rev3.1
with ESP-IDF 5.5.5 and the LVGL widgets demo.

## Configuration

Configuration in `menuconfig`.

Selection LCD display `Board Support Package(ESP32-P4) --> Display --> Select LCD type`

- Waveshare 3.4-DSI-Touch-C Display
- Waveshare 4-DSI-Touch-C Display
- Waveshare 4-DSI-TOUCH-A Display
- Waveshare 4.3-DSI-TOUCH-A Display
- Waveshare 5-DSI-TOUCH-A Display
- Waveshare 5-DSI-TOUCH-B-V2 Display (ILI9881C)
- Waveshare 7-DSI-TOUCH-A Display
- Waveshare 7-DSI-TOUCH-C Display
- Waveshare 8-DSI-TOUCH-A Display
- Waveshare 8.8-DSI-TOUCH-A Display
- Waveshare 9-DSI-Touch-B Display
- Waveshare 10.1-DSI-TOUCH-A Display (default)
- Waveshare 10.1-DSI-TOUCH-B Display

For the 5-DSI-TOUCH-B-V2, select `Waveshare 5-DSI-TOUCH-B-V2 Display (ILI9881C)`
or add this line to `sdkconfig.defaults`. The `HX8394 panel version` setting
applies only to the 5-DSI-TOUCH-A.

```ini
CONFIG_BSP_LCD_TYPE_720_1280_5_INCH_B_V2=y
```

For `Waveshare 5-DSI-TOUCH-A Display`, open `HX8394 panel version` in the same
`Display` menu. Keep `V1 (58 MHz)` for the original panel or select `V2 (65 MHz)`.
A V2 build can also use these settings in `sdkconfig.defaults`.

```ini
CONFIG_BSP_LCD_TYPE_720_1280_5_INCH_A=y
CONFIG_BSP_LCD_HX8394_V2=y
```

Selection color format `Board Support Package(ESP32-P4) --> Display --> Select LCD color format`
- RGB565 (default)
- RGB888

## Display Page


### Recommended display screen

| Product ID                                                                                                                                                                                                                                                                                | Dependency                                                                                                                      | tested |
|-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|---------------------------------------------------------------------------------------------------------------------------------|--------|
| [3.4-DSI-TOUCH-C](https://www.waveshare.com/4-dsi-touch-c.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/3/_/3.4-dsi-touch-c-1.jpg">      | [waveshare/esp_lcd_hx8394](display/lcd/esp_lcd_jd9365)                                                                          | ✅      |
| [4-DSI-TOUCH-C](https://www.waveshare.com/4-dsi-touch-c.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/4/-/4-dsi-touch-c-1.jpg">          | [waveshare/esp_lcd_hx8394](display/lcd/esp_lcd_jd9365)                                                                          | ✅      |
| [4-DSI-TOUCH-A](https://www.waveshare.com/4-dsi-touch-a.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/7/-/7-dsi-touch-a-1_1.jpg">          | esp_lcd_st7701                                                                          | ✅      |
| [4.3-DSI-TOUCH-A](https://www.waveshare.com/4.3-dsi-touch-a.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/7/-/7-dsi-touch-a-1_1.jpg">          | esp_lcd_st7701                                                                          | ✅      |
| [5-DSI-TOUCH-A](https://www.waveshare.com/5-dsi-touch-a.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/5/-/5-dsi-touch-a-1_1.jpg">        | [waveshare/esp_lcd_hx8394](display/lcd/esp_lcd_hx8394)                                                                          | ✅      |
| 5-DSI-TOUCH-B-V2 | [waveshare/esp_lcd_ili9881c](https://components.espressif.com/components/waveshare/esp_lcd_ili9881c) | ✅ |
| [7-DSI-TOUCH-A](https://www.waveshare.com/7-dsi-touch-a.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/7/-/7-dsi-touch-a-1_1.jpg">          | [waveshare/esp_lcd_ili9881c](display/lcd/esp_lcd_ili9881c)                                                                      | ✅      |
| [7-DSI-TOUCH-C](https://www.waveshare.com/7-dsi-touch-c.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/7/-/7-dsi-touch-c-1.jpg">        | [espressif/esp_lcd_ek79007](https://components.espressif.com/components/espressif/esp_lcd_ek79007)                                                                         | ✅      |
| [8-DSI-TOUCH-A](https://www.waveshare.com/8-dsi-touch-a.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/8/-/8-dsi-touch-a-1.jpg">          | [~~waveshare/esp_lcd_jd9365_8~~](display/lcd/esp_lcd_ili9881c)<br/>[waveshare/esp_lcd_jd9365](display/lcd/esp_lcd_jd9365)       | ✅      |
| [8.8-DSI-TOUCH-A](https://www.waveshare.com/8.8-dsi-touch-a.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/8/_/8.8-dsi-touch-a-1.jpg">          | [waveshare/esp_lcd_ota7290b](display/lcd/esp_lcd_ota7290b)                                                                          | ✅      |
| [9-DSI-TOUCH-B](https://www.waveshare.com/9-dsi-touch-b.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/8/-/8-dsi-touch-a-1.jpg">          | [waveshare/esp_lcd_jd9365](display/lcd/esp_lcd_jd9365)                                                                          | ✅      |
| [10.1-DSI-TOUCH-A](https://www.waveshare.com/10.1-dsi-touch-a.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/1/0/10.1-dsi-touch-a-1.jpg"> | [~~waveshare/esp_lcd_jd9365_10_1~~](display/lcd/esp_lcd_jd9365_10_1)<br/>[waveshare/esp_lcd_jd9365](display/lcd/esp_lcd_jd9365) | ✅      |
| [10.1-DSI-TOUCH-B](https://www.waveshare.com/10.1-dsi-touch-b.htm) <br/><img style="width: 150px; height: auto; display: block; margin: 0 auto;" src="https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/8/-/8-dsi-touch-a-1.jpg">    | [waveshare/esp_lcd_jd9365](display/lcd/esp_lcd_jd9365)                                                                          | ✅      |


## BackLight
```c
bsp_display_brightness_init();

bsp_display_backlight_on();

bsp_display_backlight_off();

bsp_display_brightness_set(100);
```

<!-- Autogenerated start: Dependencies -->
### Capabilities and dependencies
|  Capability |     Available    | Component                                                                                                  | Version |
|-------------|------------------|------------------------------------------------------------------------------------------------------------|---------|
|   DISPLAY   |:heavy_check_mark:| [waveshare/esp_lcd_jd9365](https://components.espressif.com/components/waveshare/esp_lcd_jd9365)           | 1.0.3   |
|   DISPLAY   |:heavy_check_mark:| [waveshare/esp_lcd_ota7290b](https://components.espressif.com/components/waveshare/esp_lcd_ota7290b)           | 1.0.0   |
|   DISPLAY   |:heavy_check_mark:| [waveshare/esp_lcd_ili9881c](https://components.espressif.com/components/waveshare/esp_lcd_ili9881c)       | ^2.1.0  |
|   DISPLAY   |:heavy_check_mark:| [waveshare/esp_lcd_hx8394](https://components.espressif.com/components/waveshare/esp_lcd_hx8394)           | ^2.2.0  |
|   DISPLAY   |:heavy_check_mark:| [espressif/esp_lcd_ek79007](https://components.espressif.com/components/espressif/esp_lcd_ek79007)             | ^1    |
|  LVGL_PORT  |:heavy_check_mark:| [espressif/esp_lvgl_adapter](https://components.espressif.com/components/espressif/esp_lvgl_adapter)       | >=0.8.0 |
|    TOUCH    |:heavy_check_mark:| [espressif/esp_lcd_touch_gt911](https://components.espressif.com/components/espressif/esp_lcd_touch_gt911) | ^1      |
|   BUTTONS   |        :x:       |                                                                                                            |         |
|    AUDIO    |:heavy_check_mark:| [espressif/esp_codec_dev](https://components.espressif.com/components/espressif/esp_codec_dev)             | ^1.5    |
|AUDIO_SPEAKER|:heavy_check_mark:|                                                                                                            |         |
|  AUDIO_MIC  |:heavy_check_mark:|                                                                                                            |         |
|    SDCARD   |:heavy_check_mark:| idf                                                                                                        | >=5.5.5 |
|     IMU     |        :x:       |                                                                                                            |         |
<!-- Autogenerated end: Dependencies -->
