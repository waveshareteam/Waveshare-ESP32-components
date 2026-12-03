# 3.97inch e-Paper

ESP-IDF 6.1 的 Waveshare 3.97 英寸黑白墨水屏裸屏驱动，适用于 SSD1677、800 × 480 像素的面板。0.1.0 提供四线 SPI、黑白全屏刷新、黑白清屏、BUSY 超时与深度休眠。缓冲区采用与 Waveshare 示例一致的 800 × 480 顺序。驱动无片上型号分支，使用 ESP-IDF 的通用 SPI Master、GPIO、定时器和 FreeRTOS API。

## 硬件连接

24 针 FPC 裸屏需要参考手册第 9 节的外围升压电路，或使用兼容的驱动板。裸屏逻辑电源和 IO 电压按面板手册设计，示例采用 3.3 V 信号。四线 SPI 选择脚 BS 接低电平。ESP 与驱动电路共地。使用 HAT+ 时，按该板说明为 VCC 供电，并使能板上的 PWR。

| 信号 | 裸屏 FPC | MCU 连接 |
| --- | --- | --- |
| SCL | 13 | 通用 SPI 主机 SCK |
| SDA | 14 | MOSI |
| CSB | 12 | 硬件片选，低有效 |
| D/C | 11 | 输出 GPIO，低为命令，高为数据 |
| RST_N | 10 | 输出 GPIO，低有效 |
| BUSY | 9 | 输入 GPIO，刷新时为高 |
| BS | 8 | GND，选择四线 SPI |

- [Waveshare 产品资料](https://www.waveshare.net/wiki/3.97inch_e-Paper_HAT+)
- [裸屏数据手册与参考电路](https://files.waveshare.com/wiki/3.97inch_e-Paper_HAT%2B/3.97inch_e-Paper.pdf)

- [Waveshare C 驱动参考](https://github.com/waveshareteam/e-Paper/blob/master/E-paper_Separate_Program/3in97_e-Paper/RaspberryPi_JetsonNano/c/lib/e-Paper/EPD_3in97.c)

## 安装

将整个 `epaper_3in97` 目录复制到 ESP-IDF 工程的 `components/`。在使用驱动的组件中将 `epaper_3in97` 加入 `idf_component_register()` 的 `PRIV_REQUIRES`。公开头文件为 `epaper_3in97.h`。在 Windows 上使用纯 ASCII、无空格的构建路径。

组件发布到 Registry 后，在使用方的 ESP-IDF 工程根目录执行以下命令。

```powershell
idf.py add-dependency "waveshare/epaper_3in97==0.1.0"
```

## 最小用法

应用先用 `spi_bus_initialize()` 初始化通用 SPI 主机，启用 DMA，并确保 `max_transfer_sz` 至少为 `EPAPER_3IN97_TRANSFER_BYTES`。SCK、MOSI 和其余 GPIO 根据开发板选择。以下使用 ESP32 示例引脚，完整的总线初始化见 [examples/basic/main/main.c](examples/basic/main/main.c)。

```c
const epaper_3in97_config_t config = {
    .spi_host = SPI2_HOST,
    .cs_gpio = GPIO_NUM_5,
    .dc_gpio = GPIO_NUM_17,
    .reset_gpio = GPIO_NUM_16,
    .busy_gpio = GPIO_NUM_4,
};

epaper_3in97_handle_t panel;
ESP_ERROR_CHECK(epaper_3in97_new(&config, &panel));
ESP_ERROR_CHECK(epaper_3in97_init(panel));
ESP_ERROR_CHECK(epaper_3in97_clear(panel, true));
ESP_ERROR_CHECK(epaper_3in97_sleep(panel));
ESP_ERROR_CHECK(epaper_3in97_del(panel));
```

显示图像时调用 `epaper_3in97_display()`，传入一帧 48,000 字节的连续缓冲区。每行 100 字节，共 480 行。位 7 对应每字节中的第一个像素，1 为白，0 为黑。API 同步等待刷新完成，默认每次 BUSY 等待最多 10 秒。休眠后或通信故障后通过 `epaper_3in97_init()` 复位面板。应用串行调用同一实例，并负责共享 SPI 总线及板级电源的生命周期。默认 SPI 时钟为 4 MHz。

## 构建示例

示例从组件源码目录加载驱动，在 `menuconfig` 的 **3.97-inch e-paper wiring** 中配置接线。示例默认引脚仅用于提供配置起点，烧录前请核对所用开发板的引脚复用、Flash/PSRAM 和启动脚。示例写入黑白棋盘格后使屏幕休眠。

在已激活 ESP-IDF 6.1 的 PowerShell 中执行以下命令。

```powershell
.\build-basic.ps1
.\build-basic.ps1 -Targets esp32,esp32c3
.\build-basic.ps1 -IncludePreview
```

默认构建 `idf.py --list-targets` 列出的全部正式芯片。`-IncludePreview` 一并构建预览芯片，过滤 Linux 主机目标。脚本会生成独立的 ASCII 临时工作目录，保留每个芯片的固件和日志。

### 构建验证结果

使用 ESP-IDF v6.1 和 Espressif GCC 15.2.0，以下 13 个硬件目标均生成了应用 ELF、应用 BIN、引导程序和分区表。

| 目标类型 | 已通过的芯片 |
| --- | --- |
| 正式目标 | ESP32、ESP32-S2、ESP32-S3、ESP32-C2、ESP32-C3、ESP32-C5、ESP32-C6、ESP32-C61、ESP32-H2、ESP32-P4 |
| 预览目标 | ESP32-H21、ESP32-H4、ESP32-S31 |

ESP32-C3 使用从 `0.1.0` 归档解包得到的组件源码和示例完成构建。

### 实屏验证结果

Waveshare ESP32-S3-ePaper-3.97 开发板完整显示了 10 列 × 6 行的黑白棋盘格。串口日志确认刷新和休眠流程正常结束。
