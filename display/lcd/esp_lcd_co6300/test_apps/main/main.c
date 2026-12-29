// SPDX-License-Identifier: Apache-2.0
#include "esp_lcd_co6300.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_io_interface.h"
#include "esp_log.h"

static unsigned window_commands;
static unsigned pixel_transfers;

static esp_err_t fake_tx_param(esp_lcd_panel_io_t *io, int cmd, const void *data, size_t size)
{
    ++window_commands;
    return ESP_OK;
}

static esp_err_t fake_tx_color(esp_lcd_panel_io_t *io, int cmd, const void *data, size_t size)
{
    ++pixel_transfers;
    return pixel_transfers == 1 ? ESP_ERR_NO_MEM : ESP_OK;
}

static void test_pixel_transfer(bool quad)
{
    esp_lcd_panel_io_t io = { .tx_param = fake_tx_param, .tx_color = fake_tx_color };
    co6300_vendor_config_t vendor = { .flags.use_qspi_interface = quad };
    const esp_lcd_panel_dev_config_t config = {
        .reset_gpio_num = -1,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor,
    };
    esp_lcd_panel_handle_t panel = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_panel_co6300(&io, &config, &panel));
    const uint16_t pixel = 0xFFFF;
    window_commands = pixel_transfers = 0;
    esp_err_t err = esp_lcd_panel_draw_bitmap(panel, 0, 0, 1, 1, &pixel);
    ESP_ERROR_CHECK(err == ESP_ERR_NO_MEM ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(window_commands == 2 && pixel_transfers == 1 ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, 0, 0, 1, 1, &pixel));
    ESP_ERROR_CHECK(window_commands == 4 && pixel_transfers == 2 ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(esp_lcd_panel_del(panel));
    ESP_LOGI("co6300_test", "%s pixel transfer retry passed", quad ? "QSPI" : "SPI");
}

#if CONFIG_IDF_TARGET_ESP32P4
#include "esp_lcd_panel_interface.h"

static esp_lcd_panel_t fake_panel;
static unsigned delete_calls;

static esp_err_t fake_delete(esp_lcd_panel_t *panel)
{
    return ++delete_calls == 1 ? ESP_ERR_INVALID_STATE : ESP_OK;
}

// Only the test executable substitutes the DPI factory. No physical bus is used.
esp_err_t __wrap_esp_lcd_new_panel_dpi(esp_lcd_dsi_bus_handle_t bus,
                                      const esp_lcd_dpi_panel_config_t *config,
                                      esp_lcd_panel_handle_t *out)
{
    fake_panel = (esp_lcd_panel_t){ .del = fake_delete };
    *out = &fake_panel;
    return ESP_OK;
}

static void test_delete_retry(const esp_lcd_dpi_panel_config_t *dpi)
{
    co6300_vendor_config_t vendor = {
        .mipi_config = { .dsi_bus = (esp_lcd_dsi_bus_handle_t)&fake_panel, .dpi_config = dpi },
        .flags.use_mipi_interface = 1,
    };
    const esp_lcd_panel_dev_config_t config = {
        .reset_gpio_num = -1,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor,
    };
    esp_lcd_panel_handle_t panel = NULL;
    delete_calls = 0;
    ESP_ERROR_CHECK(esp_lcd_new_panel_co6300((esp_lcd_panel_io_handle_t)&fake_panel, &config, &panel));
    void *context = panel->user_data;
    ESP_ERROR_CHECK(esp_lcd_panel_del(panel) == ESP_ERR_INVALID_STATE ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(delete_calls == 1 && context && panel->user_data == context ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(esp_lcd_panel_del(panel));
    ESP_ERROR_CHECK(delete_calls == 2 ? ESP_OK : ESP_FAIL);
    ESP_LOGI("co6300_test", "DPI delete retry passed");
}
#endif

void app_main(void)
{
    test_pixel_transfer(false);
    test_pixel_transfer(true);
    const spi_bus_config_t spi = CO6300_PANEL_BUS_SPI_CONFIG(-1, -1, 4096);
    const spi_bus_config_t qspi = CO6300_PANEL_BUS_QSPI_CONFIG(-1, -1, -1, -1, -1, 4096);
    const esp_lcd_panel_io_spi_config_t spi_io = CO6300_PANEL_IO_SPI_CONFIG(-1, -1, NULL, NULL);
    const esp_lcd_panel_io_spi_config_t qspi_io = CO6300_PANEL_IO_QSPI_CONFIG(-1, NULL, NULL);
    (void)spi;
    (void)qspi;
    (void)spi_io;
    (void)qspi_io;

#if SOC_MIPI_DSI_SUPPORTED
    const esp_lcd_dsi_bus_config_t bus = CO6300_PANEL_BUS_DSI_1CH_CONFIG();
    const esp_lcd_dbi_io_config_t dbi = CO6300_PANEL_IO_DBI_CONFIG();
#if ESP_IDF_VERSION_MAJOR >= 6
    const esp_lcd_dpi_panel_config_t dpi = CO6300_262_928_PANEL_60HZ_DPI_CONFIG(LCD_COLOR_FMT_RGB565);
#else
    const esp_lcd_dpi_panel_config_t dpi = CO6300_262_928_PANEL_60HZ_DPI_CONFIG(LCD_COLOR_PIXEL_FORMAT_RGB565);
#endif
    ESP_ERROR_CHECK(bus.phy_clk_src == 0 ? ESP_OK : ESP_FAIL);
#if CONFIG_CO6300_TEST_DSI_BUS
    esp_lcd_dsi_bus_handle_t handle = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_dsi_bus(&bus, &handle));
    ESP_ERROR_CHECK(esp_lcd_del_dsi_bus(handle));
    ESP_LOGI("co6300_test", "DSI bus startup passed");
#endif
    (void)dbi;
#if CONFIG_IDF_TARGET_ESP32P4
    test_delete_retry(&dpi);
#else
    (void)dpi;
#endif
#endif
}
