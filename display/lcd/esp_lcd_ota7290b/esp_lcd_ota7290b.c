/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "soc/soc_caps.h"

#if SOC_MIPI_DSI_SUPPORTED
#include "esp_check.h"
#include "esp_log.h"
#include "esp_lcd_panel_commands.h"
#include "esp_lcd_panel_interface.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_vendor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_lcd_ota7290b.h"
#include "esp_idf_version.h"
#include "i2c_bus.h"

typedef struct {
    esp_lcd_panel_io_handle_t io;
    int reset_gpio_num;
    uint8_t madctl_val; // save current value of LCD_CMD_MADCTL register
    uint8_t colmod_val; // save surrent value of LCD_CMD_COLMOD register
    const ota7290b_lcd_init_cmd_t *init_cmds;
    uint16_t init_cmds_size;
    struct {
        unsigned int reset_level: 1;
    } flags;
    // To save the original functions of MIPI DPI panel
    esp_err_t (*del)(esp_lcd_panel_t *panel);
    esp_err_t (*init)(esp_lcd_panel_t *panel);
} ota7290b_panel_t;

static const char *TAG = "ota7290b";

static esp_err_t panel_ota7290b_del(esp_lcd_panel_t *panel);
static esp_err_t panel_ota7290b_init(esp_lcd_panel_t *panel);
static esp_err_t panel_ota7290b_reset(esp_lcd_panel_t *panel);
static esp_err_t panel_ota7290b_invert_color(esp_lcd_panel_t *panel, bool invert_color_data);
static esp_err_t panel_ota7290b_disp_on_off(esp_lcd_panel_t *panel, bool on_off);

#define LCD_POWER_ADDR 0x45

static esp_err_t lcd_power_probe(i2c_bus_handle_t bus, i2c_bus_device_handle_t device)
{
#if CONFIG_I2C_BUS_BACKWARD_CONFIG
    (void)bus;
    // Probe with the write address only. No register or data byte follows.
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (!cmd)
    {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t ret = i2c_master_start(cmd);
    if (ret == ESP_OK)
    {
        ret = i2c_master_write_byte(cmd, (LCD_POWER_ADDR << 1) | I2C_MASTER_WRITE, true);
    }
    if (ret == ESP_OK)
    {
        ret = i2c_master_stop(cmd);
    }
    if (ret == ESP_OK)
    {
        ret = i2c_bus_cmd_begin(device, cmd);
        if (ret == ESP_FAIL) // Address NACK in the legacy driver
        {
            ret = ESP_ERR_NOT_FOUND;
        }
    }
    i2c_cmd_link_delete(cmd);
    return ret;
#else
    (void)device;
    i2c_master_bus_handle_t master = i2c_bus_get_internal_bus_handle(bus);
    return master ? i2c_master_probe(master, LCD_POWER_ADDR, 100) : ESP_ERR_INVALID_STATE;
#endif
}

static esp_err_t lcd_power_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = 7,
        .scl_io_num = 8,
        .master.clk_speed = 100000,
    };

    i2c_bus_handle_t bus = i2c_bus_create(I2C_NUM_1, &conf);
    i2c_bus_device_handle_t device = bus ? i2c_bus_device_create(bus, LCD_POWER_ADDR, 0) : NULL;
    if (!device)
    {
        return ESP_FAIL;
    }

    static const struct
    {
        uint8_t reg;
        uint8_t value;
        uint16_t delay_ms;
    } power_sequence[] = {
        {0x95, 0x11, 0},
        {0x95, 0x17, 0},
        {0x96, 0x00, 100},
        {0x96, 0xFF, 0},
    };
    esp_err_t ret = lcd_power_probe(bus, device);
    for (size_t i = 0; ret == ESP_OK && i < sizeof(power_sequence) / sizeof(power_sequence[0]); i++)
    {
        ret = i2c_bus_write_bytes(device, power_sequence[i].reg, 1, &power_sequence[i].value);
        if (ret == ESP_OK && power_sequence[i].delay_ms)
        {
            vTaskDelay(pdMS_TO_TICKS(power_sequence[i].delay_ms));
        }
    }

    // Release only the temporary device. Touch may share the bus.
    esp_err_t delete_ret = i2c_bus_device_delete(&device);
    if (ret != ESP_OK && delete_ret != ESP_OK)
    {
        ESP_LOGW(TAG, "Failed to delete LCD power device (%s)", esp_err_to_name(delete_ret));
    }
    if (ret == ESP_OK && delete_ret == ESP_OK)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    return ret == ESP_OK ? delete_ret : ret;
}

esp_err_t esp_lcd_new_panel_ota7290b(const esp_lcd_panel_io_handle_t io, const esp_lcd_panel_dev_config_t *panel_dev_config,
                                   esp_lcd_panel_handle_t *ret_panel)
{
    ESP_LOGI(TAG, "version: %d.%d.%d", ESP_LCD_OTA7290B_VER_MAJOR, ESP_LCD_OTA7290B_VER_MINOR,
             ESP_LCD_OTA7290B_VER_PATCH);
    ESP_RETURN_ON_FALSE(io && panel_dev_config && ret_panel, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    ota7290b_vendor_config_t *vendor_config = (ota7290b_vendor_config_t *)panel_dev_config->vendor_config;
    ESP_RETURN_ON_FALSE(vendor_config && vendor_config->mipi_config.dpi_config && vendor_config->mipi_config.dsi_bus, ESP_ERR_INVALID_ARG, TAG,
                        "invalid vendor config");

    esp_err_t ret = ESP_OK;
    ota7290b_panel_t *ota7290b = (ota7290b_panel_t *)calloc(1, sizeof(ota7290b_panel_t));
    ESP_RETURN_ON_FALSE(ota7290b, ESP_ERR_NO_MEM, TAG, "no mem for ota7290b panel");

    if (panel_dev_config->reset_gpio_num >= 0) {
        gpio_config_t io_conf = {
            .mode = GPIO_MODE_OUTPUT,
            .pin_bit_mask = 1ULL << panel_dev_config->reset_gpio_num,
        };
        ESP_GOTO_ON_ERROR(gpio_config(&io_conf), err, TAG, "configure GPIO for RST line failed");
    }

    switch (panel_dev_config->rgb_ele_order) {
    case LCD_RGB_ELEMENT_ORDER_RGB:
        ota7290b->madctl_val = 0;
        break;
    case LCD_RGB_ELEMENT_ORDER_BGR:
        ota7290b->madctl_val |= LCD_CMD_BGR_BIT;
        break;
    default:
        ESP_GOTO_ON_FALSE(false, ESP_ERR_NOT_SUPPORTED, err, TAG, "unsupported color space");
        break;
    }

    ota7290b->io = io;
    ota7290b->init_cmds = vendor_config->init_cmds;
    ota7290b->init_cmds_size = vendor_config->init_cmds_size;
    ota7290b->reset_gpio_num = panel_dev_config->reset_gpio_num;
    ota7290b->flags.reset_level = panel_dev_config->flags.reset_active_high;

    esp_err_t power_ret = lcd_power_init();
    if (power_ret != ESP_OK && power_ret != ESP_ERR_NOT_FOUND)
    {
        ESP_LOGW(TAG, "Optional LCD power initialization failed (%s)", esp_err_to_name(power_ret));
    }

    // Create MIPI DPI panel
    esp_lcd_panel_handle_t panel_handle = NULL;
    ESP_GOTO_ON_ERROR(esp_lcd_new_panel_dpi(vendor_config->mipi_config.dsi_bus, vendor_config->mipi_config.dpi_config, &panel_handle), err, TAG,
                      "create MIPI DPI panel failed");
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    ESP_GOTO_ON_ERROR(esp_lcd_dpi_panel_enable_dma2d(panel_handle), err_dpi, TAG, "enable MIPI DPI DMA2D failed");
#endif
    ESP_LOGD(TAG, "new MIPI DPI panel @%p", panel_handle);

    // Save the original functions of MIPI DPI panel
    ota7290b->del = panel_handle->del;
    ota7290b->init = panel_handle->init;
    // Overwrite the functions of MIPI DPI panel
    panel_handle->del = panel_ota7290b_del;
    panel_handle->init = panel_ota7290b_init;
    panel_handle->reset = panel_ota7290b_reset;
    panel_handle->invert_color = panel_ota7290b_invert_color;
    panel_handle->disp_on_off = panel_ota7290b_disp_on_off;
    panel_handle->user_data = ota7290b;
    *ret_panel = panel_handle;
    ESP_LOGD(TAG, "new ota7290b panel @%p", ota7290b);

    return ESP_OK;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
err_dpi:
    ESP_ERROR_CHECK_WITHOUT_ABORT(panel_handle->del(panel_handle));
#endif
err:
    if (ota7290b) {
        if (panel_dev_config->reset_gpio_num >= 0) {
            gpio_reset_pin(panel_dev_config->reset_gpio_num);
        }
        free(ota7290b);
    }
    return ret;
}

static const ota7290b_lcd_init_cmd_t vendor_specific_init_default[] = {
//  {cmd, { data }, data_size, delay_ms}
    {0x11, (uint8_t []){0x00}, 1, 120},
    {0x29, (uint8_t []){0x00}, 1, 20},
};

static esp_err_t panel_ota7290b_del(esp_lcd_panel_t *panel)
{
    ota7290b_panel_t *ota7290b = (ota7290b_panel_t *)panel->user_data;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    // The caller may have already disabled DMA2D. Let DPI deletion check the actual state.
    esp_err_t ret = esp_lcd_dpi_panel_disable_dma2d(panel);
    ESP_RETURN_ON_FALSE(ret == ESP_OK || ret == ESP_ERR_INVALID_STATE, ret, TAG, "disable MIPI DPI DMA2D failed");
#endif
    ESP_RETURN_ON_ERROR(ota7290b->del(panel), TAG, "del ota7290b panel failed");
    if (ota7290b->reset_gpio_num >= 0) {
        gpio_reset_pin(ota7290b->reset_gpio_num);
    }
    ESP_LOGD(TAG, "del ota7290b panel @%p", ota7290b);
    free(ota7290b);

    return ESP_OK;
}

static esp_err_t panel_ota7290b_init(esp_lcd_panel_t *panel)
{
    ota7290b_panel_t *ota7290b = (ota7290b_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = ota7290b->io;
    const ota7290b_lcd_init_cmd_t *init_cmds = NULL;
    uint16_t init_cmds_size = 0;
    bool is_cmd_overwritten = false;

    uint8_t ID[3];
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_rx_param(io, 0x04, ID, 3), TAG, "read ID failed");

    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_MADCTL, (uint8_t[]) {
        ota7290b->madctl_val,
    }, 1), TAG, "send command failed");

    // vendor specific initialization, it can be different between manufacturers
    // should consult the LCD supplier for initialization sequence code
    if (ota7290b->init_cmds) {
        init_cmds = ota7290b->init_cmds;
        init_cmds_size = ota7290b->init_cmds_size;
    } else {
        init_cmds = vendor_specific_init_default;
        init_cmds_size = sizeof(vendor_specific_init_default) / sizeof(ota7290b_lcd_init_cmd_t);
    }

    for (int i = 0; i < init_cmds_size; i++) {
        // Check if the command has been used or conflicts with the internal
        if (init_cmds[i].data_bytes > 0) {
            switch (init_cmds[i].cmd) {
            case LCD_CMD_MADCTL:
                is_cmd_overwritten = true;
                ota7290b->madctl_val = ((uint8_t *)init_cmds[i].data)[0];
                break;
            default:
                is_cmd_overwritten = false;
                break;
            }

            if (is_cmd_overwritten) {
                is_cmd_overwritten = false;
                ESP_LOGW(TAG, "The %02Xh command has been used and will be overwritten by external initialization sequence",
                         init_cmds[i].cmd);
            }
        }

        // Send command
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, init_cmds[i].cmd, init_cmds[i].data, init_cmds[i].data_bytes), TAG, "send command failed");
        vTaskDelay(pdMS_TO_TICKS(init_cmds[i].delay_ms));
    }
    ESP_LOGD(TAG, "send init commands success");

    ESP_RETURN_ON_ERROR(ota7290b->init(panel), TAG, "init MIPI DPI panel failed");

    return ESP_OK;
}

static esp_err_t panel_ota7290b_reset(esp_lcd_panel_t *panel)
{
    ota7290b_panel_t *ota7290b = (ota7290b_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = ota7290b->io;

    // Perform hardware reset
    if (ota7290b->reset_gpio_num >= 0) {
        gpio_set_level(ota7290b->reset_gpio_num, !ota7290b->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(5));
        gpio_set_level(ota7290b->reset_gpio_num, ota7290b->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(ota7290b->reset_gpio_num, !ota7290b->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(120));
    } else if (io) { // Perform software reset
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_SWRESET, NULL, 0), TAG, "send command failed");
        vTaskDelay(pdMS_TO_TICKS(120));
    }

    return ESP_OK;
}

static esp_err_t panel_ota7290b_invert_color(esp_lcd_panel_t *panel, bool invert_color_data)
{
    ota7290b_panel_t *ota7290b = (ota7290b_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = ota7290b->io;
    uint8_t command = 0;

    ESP_RETURN_ON_FALSE(io, ESP_ERR_INVALID_STATE, TAG, "invalid panel IO");

    if (invert_color_data) {
        command = LCD_CMD_INVON;
    } else {
        command = LCD_CMD_INVOFF;
    }
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, command, NULL, 0), TAG, "send command failed");

    return ESP_OK;
}

static esp_err_t panel_ota7290b_disp_on_off(esp_lcd_panel_t *panel, bool on_off)
{
    ota7290b_panel_t *ota7290b = (ota7290b_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = ota7290b->io;
    int command = 0;

    if (on_off) {
        command = LCD_CMD_DISPON;
    } else {
        command = LCD_CMD_DISPOFF;
    }
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, command, NULL, 0), TAG, "send command failed");
    return ESP_OK;
}
#endif
