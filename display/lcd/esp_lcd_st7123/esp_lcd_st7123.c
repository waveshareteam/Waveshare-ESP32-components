/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdlib.h>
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
#include "esp_lcd_st7123.h"
#include "lcd_st7123_board_init.h"

#define ESP_LCD_ST7123_VER_MAJOR 1
#define ESP_LCD_ST7123_VER_MINOR 0
#define ESP_LCD_ST7123_VER_PATCH 2

#define ST7123_CMD_GS_BIT       (1 << 0)
#define ST7123_CMD_SS_BIT       (1 << 1)

typedef struct {
    esp_lcd_panel_io_handle_t io;
    int reset_gpio_num;
    uint8_t madctl_val; // save current value of LCD_CMD_MADCTL register
    const st7123_lcd_init_cmd_t *init_cmds;
    uint16_t init_cmds_size;
    struct {
        unsigned int reset_level: 1;
    } flags;
    // To save the original functions of MIPI DPI panel
    esp_err_t (*del)(esp_lcd_panel_t *panel);
    esp_err_t (*init)(esp_lcd_panel_t *panel);
} st7123_panel_t;

static const char *TAG = "st7123";

static esp_err_t panel_st7123_del(esp_lcd_panel_t *panel);
static esp_err_t panel_st7123_init(esp_lcd_panel_t *panel);
static esp_err_t panel_st7123_reset(esp_lcd_panel_t *panel);
static esp_err_t panel_st7123_invert_color(esp_lcd_panel_t *panel, bool invert_color_data);
static esp_err_t panel_st7123_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y);
static esp_err_t panel_st7123_disp_on_off(esp_lcd_panel_t *panel, bool on_off);

static esp_err_t st7123_configure_i2c(i2c_master_bus_handle_t bus)
{
    const bool own_bus = (bus == NULL);
    if (own_bus) {
        const i2c_master_bus_config_t bus_config = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = GPIO_NUM_7,
            .scl_io_num = GPIO_NUM_8,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_config, &bus), TAG,
                            "cannot create I2C0, pass the existing display bus in i2c_bus if shared");
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x45,
        .scl_speed_hz = 100000,
    };
    static const struct {
        uint8_t bytes[2];
        uint16_t delay_ms;
    } sequence[] = {
        {{0x95, 0x11}, 0},
        {{0x95, 0x17}, 0},
        {{0x96, 0x00}, 100},
        {{0x96, 0xFF}, 1000},
    };
    i2c_master_dev_handle_t device = NULL;
    esp_err_t ret = i2c_master_probe(bus, device_config.device_address, 100);
    if (ret == ESP_ERR_NOT_FOUND) {
        ESP_LOGI(TAG, "I2C 0x45 not found, skipping register writes");
        ret = ESP_OK;
        goto cleanup;
    }
    ESP_GOTO_ON_ERROR(ret, cleanup, TAG, "I2C 0x45 probe failed");
    ESP_LOGI(TAG, "I2C 0x45 ACK");

    ESP_GOTO_ON_ERROR(i2c_master_bus_add_device(bus, &device_config, &device), cleanup, TAG, "add I2C 0x45 failed");
    for (size_t i = 0; i < sizeof(sequence) / sizeof(sequence[0]); i++) {
        ESP_GOTO_ON_ERROR(i2c_master_transmit(device, sequence[i].bytes, sizeof(sequence[i].bytes), 100),
                          cleanup, TAG, "I2C 0x45 write 0x%02x=0x%02x failed", sequence[i].bytes[0], sequence[i].bytes[1]);
        if (sequence[i].delay_ms) {
            vTaskDelay(pdMS_TO_TICKS(sequence[i].delay_ms));
        }
    }
    ESP_LOGI(TAG, "I2C 0x45 register writes complete");

cleanup:
    if (device) {
        esp_err_t err = i2c_master_bus_rm_device(device);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "remove I2C 0x45 failed (%s)", esp_err_to_name(err));
            if (ret == ESP_OK) {
                ret = err;
            }
        }
    }
    if (own_bus) {
        esp_err_t err = i2c_del_master_bus(bus);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "release I2C0 failed (%s)", esp_err_to_name(err));
            if (ret == ESP_OK) {
                ret = err;
            }
        }
    }
    return ret;
}

esp_err_t esp_lcd_new_panel_st7123(const esp_lcd_panel_io_handle_t io, const esp_lcd_panel_dev_config_t *panel_dev_config,
                                   esp_lcd_panel_handle_t *ret_panel)
{
    ESP_LOGI(TAG, "version: %d.%d.%d", ESP_LCD_ST7123_VER_MAJOR, ESP_LCD_ST7123_VER_MINOR,
             ESP_LCD_ST7123_VER_PATCH);
    ESP_RETURN_ON_FALSE(io && panel_dev_config && ret_panel, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    const st7123_vendor_config_t *vendor_config = panel_dev_config->vendor_config;
    ESP_RETURN_ON_FALSE(vendor_config && vendor_config->mipi_config.dpi_config && vendor_config->mipi_config.dsi_bus, ESP_ERR_INVALID_ARG, TAG,
                        "invalid vendor config");

    esp_err_t ret = ESP_OK;
    st7123_panel_t *st7123 = (st7123_panel_t *)calloc(1, sizeof(st7123_panel_t));
    ESP_RETURN_ON_FALSE(st7123, ESP_ERR_NO_MEM, TAG, "no mem for st7123 panel");

    if (panel_dev_config->reset_gpio_num >= 0) {
        gpio_config_t io_conf = {
            .mode = GPIO_MODE_OUTPUT,
            .pin_bit_mask = 1ULL << panel_dev_config->reset_gpio_num,
        };
        ESP_GOTO_ON_ERROR(gpio_config(&io_conf), err, TAG, "configure GPIO for RST line failed");
    }

    switch (panel_dev_config->rgb_ele_order) {
    case LCD_RGB_ELEMENT_ORDER_RGB:
        st7123->madctl_val = 0;
        break;
    case LCD_RGB_ELEMENT_ORDER_BGR:
        st7123->madctl_val |= LCD_CMD_BGR_BIT;
        break;
    default:
        ESP_GOTO_ON_FALSE(false, ESP_ERR_NOT_SUPPORTED, err, TAG, "unsupported color space");
        break;
    }

    st7123->io = io;
    st7123->init_cmds = vendor_config->init_cmds;
    st7123->init_cmds_size = vendor_config->init_cmds_size;
    st7123->reset_gpio_num = panel_dev_config->reset_gpio_num;
    st7123->flags.reset_level = panel_dev_config->flags.reset_active_high;

    ESP_GOTO_ON_ERROR(st7123_configure_i2c(vendor_config->i2c_bus), err, TAG, "I2C setup failed");

    // Create MIPI DPI panel
    esp_lcd_panel_handle_t panel_handle = NULL;
    ESP_GOTO_ON_ERROR(esp_lcd_new_panel_dpi(vendor_config->mipi_config.dsi_bus, vendor_config->mipi_config.dpi_config, &panel_handle), err, TAG,
                      "create MIPI DPI panel failed");
    ESP_LOGD(TAG, "new MIPI DPI panel @%p", panel_handle);

    // Save the original functions of MIPI DPI panel
    st7123->del = panel_handle->del;
    st7123->init = panel_handle->init;
    // Overwrite the functions of MIPI DPI panel
    panel_handle->del = panel_st7123_del;
    panel_handle->init = panel_st7123_init;
    panel_handle->reset = panel_st7123_reset;
    panel_handle->mirror = panel_st7123_mirror;
    panel_handle->invert_color = panel_st7123_invert_color;
    panel_handle->disp_on_off = panel_st7123_disp_on_off;
    panel_handle->user_data = st7123;
    *ret_panel = panel_handle;
    ESP_LOGD(TAG, "new st7123 panel @%p", st7123);

    return ESP_OK;

err:
    if (st7123) {
        if (panel_dev_config->reset_gpio_num >= 0) {
            gpio_reset_pin(panel_dev_config->reset_gpio_num);
        }
        free(st7123);
    }
    return ret;
}

static esp_err_t panel_st7123_del(esp_lcd_panel_t *panel)
{
    st7123_panel_t *st7123 = (st7123_panel_t *)panel->user_data;

    ESP_RETURN_ON_ERROR(st7123->del(panel), TAG, "delete MIPI DPI panel failed");
    if (st7123->reset_gpio_num >= 0) {
        gpio_reset_pin(st7123->reset_gpio_num);
    }
    ESP_LOGD(TAG, "del st7123 panel @%p", st7123);
    free(st7123);

    return ESP_OK;
}

static esp_err_t panel_st7123_init(esp_lcd_panel_t *panel)
{
    st7123_panel_t *st7123 = (st7123_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7123->io;
    size_t init_cmds_size = st7123->init_cmds_size;
    const st7123_lcd_init_cmd_t *init_cmds = st7123->init_cmds;
    if (!init_cmds) {
        init_cmds = lcd_st7123_board_init_cmds(&init_cmds_size);
    }

    for (size_t i = 0; i < init_cmds_size; i++) {
        if (init_cmds[i].cmd == LCD_CMD_MADCTL && init_cmds[i].data_bytes > 0) {
            st7123->madctl_val = ((const uint8_t *)init_cmds[i].data)[0];
        }

        // Send command
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, init_cmds[i].cmd, init_cmds[i].data, init_cmds[i].data_bytes), TAG, "send command failed");
        vTaskDelay(pdMS_TO_TICKS(init_cmds[i].delay_ms));
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    ESP_LOGD(TAG, "send init commands success");

    ESP_RETURN_ON_ERROR(st7123->init(panel), TAG, "init MIPI DPI panel failed");

    return ESP_OK;
}

static esp_err_t panel_st7123_reset(esp_lcd_panel_t *panel)
{
    st7123_panel_t *st7123 = (st7123_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7123->io;

    // Perform hardware reset
    if (st7123->reset_gpio_num >= 0) {
        gpio_set_level(st7123->reset_gpio_num, !st7123->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(5));
        gpio_set_level(st7123->reset_gpio_num, st7123->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(st7123->reset_gpio_num, !st7123->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(120));
    } else if (io) { // Perform software reset
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_SWRESET, NULL, 0), TAG, "send command failed");
        vTaskDelay(pdMS_TO_TICKS(120));
    }

    return ESP_OK;
}

static esp_err_t panel_st7123_invert_color(esp_lcd_panel_t *panel, bool invert_color_data)
{
    st7123_panel_t *st7123 = (st7123_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7123->io;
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

static esp_err_t panel_st7123_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y)
{
    st7123_panel_t *st7123 = (st7123_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7123->io;
    uint8_t madctl_val = st7123->madctl_val;

    ESP_RETURN_ON_FALSE(io, ESP_ERR_INVALID_STATE, TAG, "invalid panel IO");

    // Control mirror through LCD command
    if (mirror_x) {
        madctl_val |= ST7123_CMD_GS_BIT;
    } else {
        madctl_val &= ~ST7123_CMD_GS_BIT;
    }
    if (mirror_y) {
        madctl_val |= ST7123_CMD_SS_BIT;
    } else {
        madctl_val &= ~ST7123_CMD_SS_BIT;
    }

    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_MADCTL, (uint8_t []) {
        madctl_val
    }, 1), TAG, "send command failed");
    st7123->madctl_val = madctl_val;

    return ESP_OK;
}

static esp_err_t panel_st7123_disp_on_off(esp_lcd_panel_t *panel, bool on_off)
{
    st7123_panel_t *st7123 = (st7123_panel_t *)panel->user_data;
    esp_lcd_panel_io_handle_t io = st7123->io;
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
