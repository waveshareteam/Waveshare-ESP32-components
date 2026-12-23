# ESP LCD ST7123

[English](README.md)

本组件基于 Waveshare ESP32-P4-Touch-LCD-6.25 的 Arduino P4DisplayTest 1.0.2
驱动，使用 MIPI-DSI 接口，要求 ESP-IDF 5.5.5 或更高版本。应用负责供电和背光，
触摸功能需要单独的驱动。

## 添加组件

将本目录复制到 `components/esp_lcd_st7123`，或在组件发布后运行
`idf.py add-dependency "waveshare/esp_lcd_st7123^1.0.2"`。在应用中包含
`esp_lcd_st7123.h`。DSI 总线、DBI 接口和供电配置见[彩条测试](test_apps/main/test_esp_lcd_st7123.c)。

## 初始化屏幕

通过 `i2c_bus` 传入板上已有的同步 I2C 主总线句柄，驱动会保留这条总线。
该字段为 `NULL` 时，驱动会在 GPIO7（SDA）和 GPIO8（SCL）上临时创建 I2C0。
使用此默认配置前，请确认端口和引脚空闲。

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

驱动在创建 DPI 面板前探测 7 位地址 `0x45`。请确保该地址仅分配给显示模组。
收到 ACK 后，驱动以 100 kHz 依次写入 `95=11`、`95=17`、`96=00`、`96=FF`
（十六进制），第三次写入后等待 100 ms，最后一次写入后等待 1000 ms。
地址无应答时跳过写入和延时，继续初始化。遇到其他 I2C 错误时停止创建面板并返回错误。

默认的 25 条 DSI 指令来自 `lcd_st7123_board_init_cmds()`。如需自定义，
将 `init_cmds` 指向静态指令数组，并将 `init_cmds_size` 设为数组元素数。
本板使用 720 × 1560 RGB565、78 MHz DPI 时钟和两条各 1300 Mbps 的数据通道。
按后肩、同步脉宽、前肩的顺序，水平时序为 8/2/8，垂直时序为 16/2/206。

## 运行彩条测试

在 `test_apps` 目录运行以下命令，目标为配有 16 MB Flash 和 PSRAM 的 ESP32-P4 v3.1。

```sh
idf.py set-target esp32p4
idf.py build
idf.py -p PORT flash monitor
```

测试期间触摸复位引脚保持低电平。程序检查 I2C0 是否仍可使用，并统计一秒内的 DPI
刷新次数。UART0 输出探测结果和刷新计数，至少完成两帧后输出 `PASS`。请目视确认
屏幕上有八条竖向彩条，最左侧为白色，最右侧为黑色。
