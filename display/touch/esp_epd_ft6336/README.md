# esp_epd_ft6336

`esp_epd_ft6336` 0.1.0 是面向 FT6336 电容触控面板的 ESP-IDF C 组件。它使用调用方创建的 I²C 主机总线，以一次寄存器读事务获取最多两个活动触点，返回坐标和触点 ID。总线、面板供电、复位和可选中断由应用配置。驱动可在业务任务中轮询，也可由应用的 GPIO 中断唤醒任务后读取。

## 兼容性

组件面向 ESP-IDF 5.5.x 和 6.1.x 中提供硬件 I²C 主机驱动的 ESP32 系列目标。ESP-IDF v5.5.6 的 ESP32-H4 预览目标未启用硬件 I²C 主机支持，ESP32-H4 请使用 6.1.x。每个 SDK 的预览芯片列表由 `idf.py --preview --list-targets` 给出。

FT6336 使用七位地址 `0x38`。默认 I²C 时钟为 400 kHz，可通过配置降速。微雪 ESP32-S3-Touch-ePaper-1.54 V2 的触摸接线为 SDA GPIO47、SCL GPIO48、低有效 RST GPIO7、INT GPIO21，触摸尺寸为 200 × 200。基础示例采用轮询。 [微雪 13_FT6336_Test](https://docs.waveshare.net/ESP32-S3-ePaper-1.54/ESP-IDF/#13_ft6336_test) · [V2 示例引脚定义](https://github.com/waveshareteam/ESP32-S3-ePaper-1.54/blob/main/02_Example/ESP-IDF/V2/13_FT6336_Test/main/user_config.h)

## 安装与使用

把组件复制进应用的 `components/esp_epd_ft6336/`。其他组件可用 `PRIV_REQUIRES esp_epd_ft6336` 声明依赖。Registry 发布后，可在应用的 `main/idf_component.yml` 中，用实际发布命名空间替换示例中的 `waveshare`。

```yaml
dependencies:
  waveshare/esp_epd_ft6336: "0.1.0"
```

已创建 I²C 主机总线、完成面板上电和复位后，可按以下方式读取一帧。

```c
#include "esp_epd_ft6336.h"

esp_epd_ft6336_config_t config = ESP_EPD_FT6336_CONFIG_DEFAULT(200, 200);
esp_epd_ft6336_handle_t touch;
ESP_ERROR_CHECK(esp_epd_ft6336_new(bus, &config, &touch));

esp_epd_ft6336_point_t points[ESP_EPD_FT6336_MAX_POINTS];
uint8_t count;
esp_err_t err = esp_epd_ft6336_read(touch, points, &count);
/* err == ESP_OK 时使用 points[0..count-1]。count 为 0 表示没有触点。 */

/* 停止读取后，先删除触摸设备，再由总线所有者释放总线。 */
ESP_ERROR_CHECK(esp_epd_ft6336_del(touch));
```

每次读取成功返回当前帧。应用可用触点数从非零变为零判断全部释放，I²C 错误通过返回值报告。若使用 `swap_xy`，宽高按交换后的输出方向设置。驱动按交换、限幅、镜像的顺序处理坐标，输出范围始终是 `0..width-1` 和 `0..height-1`。

## 构建基础示例

在已激活 ESP-IDF 的终端中进入 `examples/basic`，选择芯片并构建。

```sh
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
```

在 ESP32-S3 上，选择 `menuconfig → FT6336 example → Waveshare ESP32-S3-Touch-ePaper-1.54 V2 wiring`，或在同一菜单中配置自己的 SDA、SCL、RST 和触摸尺寸。外接面板使用适当的供电和 I²C 上拉。设备运行后，串口打印触点 ID、X、Y 和释放状态。完整示例见 [main.c](examples/basic/main/main.c)。

## 触摸组件规范整理

| 项目 | Waveshare 同类组件约定 | 本组件 |
| --- | --- | --- |
| 目录和文件 | `display/touch/<组件>/` 下有清单、CMake、许可证、README、公开头文件和驱动源文件 | 按本地模板把头文件、实现放入 `include/`、`src/` |
| 总线与接口 | 现有触摸组件接收调用方创建的 I²C Panel IO，使用 `esp_lcd_touch` 配置方向与坐标 | 接收原生 `i2c_master_bus_handle_t`，基础示例验证轮询及坐标输出 |
| 版本与依赖 | 用清单声明 IDF 和依赖，CMake 声明源码及公开或私有依赖 | MIT，ESP-IDF 5.5.x / 6.1.x，公开依赖 `esp_driver_i2c` |
| 验证与发布 | 部分组件含 `test_apps`，上游发布工作流登记组件路径 | `examples/basic` 提供本地验证入口。`test_apps` 复用基础示例作为 CI 构建入口 |

[Waveshare 触摸组件目录](https://github.com/waveshareteam/Waveshare-ESP32-components/tree/master/display/touch) · [含 test_apps 的 CST328 示例](https://github.com/waveshareteam/Waveshare-ESP32-components/tree/master/display/touch/esp_lcd_touch_cst328)
