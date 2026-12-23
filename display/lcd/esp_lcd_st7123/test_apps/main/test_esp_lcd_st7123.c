/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdatomic.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_attr.h"
#include "esp_idf_version.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_st7123.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TP_RST   GPIO_NUM_23
#define LCD_BL   GPIO_NUM_26
#define LCD_RST  GPIO_NUM_27

static const char *TAG = "st7123_test";
static atomic_uint s_frames;

static bool IRAM_ATTR count_frame(esp_lcd_panel_handle_t panel, esp_lcd_dpi_panel_event_data_t *edata, void *ctx)
{
    atomic_fetch_add_explicit(&s_frames, 1, memory_order_relaxed);
    return false;
}

static void draw_color_bars(esp_lcd_panel_handle_t panel, int width, int height)
{
    static const uint16_t colors[] = {0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000};
    void *buffer = NULL;
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_get_frame_buffer(panel, 1, &buffer));
    uint16_t *pixels = buffer;
    for (int y = 0; y < height; y++) {
        for (int x = 0; x < width; x++) {
            pixels[y * width + x] = colors[x * (sizeof(colors) / sizeof(colors[0])) / width];
        }
    }
    ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, 0, 0, width, height, buffer));
}

void app_main(void)
{
    // Keep touch in reset and the active-low backlight off during panel startup.
    const gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << TP_RST) | (1ULL << LCD_BL),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_set_level(LCD_BL, 1));
    ESP_ERROR_CHECK(gpio_set_level(TP_RST, 0));
    ESP_ERROR_CHECK(gpio_config(&outputs));

    i2c_master_bus_handle_t i2c_bus = NULL;
    const i2c_master_bus_config_t i2c_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = GPIO_NUM_7,
        .scl_io_num = GPIO_NUM_8,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_config, &i2c_bus));

    esp_ldo_channel_handle_t phy_ldo = NULL;
    const esp_ldo_channel_config_t phy_config = {.chan_id = 3, .voltage_mv = 2500};
    ESP_ERROR_CHECK(esp_ldo_acquire_channel(&phy_config, &phy_ldo));

    esp_lcd_dsi_bus_handle_t dsi_bus = NULL;
    const esp_lcd_dsi_bus_config_t dsi_config = ST7123_PANEL_BUS_DSI_2CH_CONFIG();
    ESP_ERROR_CHECK(esp_lcd_new_dsi_bus(&dsi_config, &dsi_bus));
    esp_lcd_panel_io_handle_t io = NULL;
    const esp_lcd_dbi_io_config_t dbi_config = ST7123_PANEL_IO_DBI_CONFIG();
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_dbi(dsi_bus, &dbi_config, &io));

    const esp_lcd_dpi_panel_config_t dpi = ST7123_1560_720_PANEL_60HZ_DPI_CONFIG_CF(LCD_COLOR_FMT_RGB565);
    st7123_vendor_config_t vendor = {
        .mipi_config = {.dsi_bus = dsi_bus, .dpi_config = &dpi},
        .i2c_bus = i2c_bus,
    };
    const esp_lcd_panel_dev_config_t config = {
        .reset_gpio_num = LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor,
    };
    esp_lcd_panel_handle_t panel = NULL;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    // Exercise deletion before panel initialization starts frame transfers.
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7123(io, &config, &panel));
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_enable_dma2d(panel));
    ESP_LOGI(TAG, "Expect ESP_ERR_INVALID_STATE while DMA2D is enabled");
    ESP_ERROR_CHECK(esp_lcd_panel_del(panel) == ESP_ERR_INVALID_STATE ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_disable_dma2d(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_del(panel));
    panel = NULL;
    ESP_LOGI(TAG, "Panel delete retry succeeded after disabling DMA2D");
#endif
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7123(io, &config, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));

    // Check the caller still owns I2C0. The board's RTC is optional for this test.
    i2c_master_bus_handle_t current_bus = NULL;
    ESP_ERROR_CHECK(i2c_master_get_bus_handle(I2C_NUM_0, &current_bus));
    ESP_ERROR_CHECK(current_bus == i2c_bus ? ESP_OK : ESP_ERR_INVALID_STATE);
    esp_err_t probe = i2c_master_probe(i2c_bus, 0x51, 100);
    if (probe != ESP_ERR_NOT_FOUND) {
        ESP_ERROR_CHECK(probe);
    }
    ESP_LOGI(TAG, "Shared I2C0 retained, 0x51 %s", probe == ESP_OK ? "ACK" : "not found");

    draw_color_bars(panel, dpi.video_timing.h_size, dpi.video_timing.v_size);
    const esp_lcd_dpi_panel_event_callbacks_t callbacks = {
#if ESP_IDF_VERSION_MAJOR == 6 && ESP_IDF_VERSION_MINOR == 0
        .on_refresh_done = count_frame,
#else
        .on_frame_buf_complete = count_frame,
#endif
    };
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_register_event_callbacks(panel, &callbacks, NULL));
    vTaskDelay(pdMS_TO_TICKS(1000));
    unsigned frames = atomic_load_explicit(&s_frames, memory_order_relaxed);
    ESP_LOGI(TAG, "DPI refresh count in 1 s: %u", frames);
    ESP_ERROR_CHECK(frames >= 2 ? ESP_OK : ESP_ERR_TIMEOUT);
    ESP_ERROR_CHECK(gpio_set_level(LCD_BL, 0));
    ESP_LOGI(TAG, "PASS: 720x1560 RGB565 color bars, backlight on");
}
