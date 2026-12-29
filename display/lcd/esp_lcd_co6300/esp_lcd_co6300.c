/*
 * SPDX-FileCopyrightText: 2023-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "soc/soc_caps.h"
#include "esp_check.h"
#include "esp_lcd_types.h"

#include "esp_lcd_co6300.h"
#include "esp_lcd_co6300_interface.h"

static const char *TAG = "co6300";

esp_err_t esp_lcd_new_panel_co6300(const esp_lcd_panel_io_handle_t io, const esp_lcd_panel_dev_config_t *panel_dev_config,
                                   esp_lcd_panel_handle_t *ret_panel)
{
    ESP_RETURN_ON_FALSE(panel_dev_config && ret_panel, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");
#if SOC_MIPI_DSI_SUPPORTED
    const co6300_vendor_config_t *vendor_config = panel_dev_config->vendor_config;
    if (vendor_config && vendor_config->flags.use_mipi_interface) {
        return esp_lcd_new_panel_co6300_mipi(io, panel_dev_config, ret_panel);
    }
#endif
    return esp_lcd_new_panel_co6300_spi(io, panel_dev_config, ret_panel);
}
