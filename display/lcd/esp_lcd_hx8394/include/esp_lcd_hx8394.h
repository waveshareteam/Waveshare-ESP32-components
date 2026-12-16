#pragma once

#include <stdint.h>
#include "sdkconfig.h"
#include "soc/soc_caps.h"

#if SOC_MIPI_DSI_SUPPORTED
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_idf_version.h"

#ifndef WAVESHARE_LCD_DPI_CONFIG_COLOR_FORMAT
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#ifndef LCD_COLOR_PIXEL_FORMAT_RGB565
#define LCD_COLOR_PIXEL_FORMAT_RGB565 LCD_COLOR_FMT_RGB565
#endif
#ifndef LCD_COLOR_PIXEL_FORMAT_RGB666
#define LCD_COLOR_PIXEL_FORMAT_RGB666 LCD_COLOR_FMT_RGB888
#endif
#ifndef LCD_COLOR_PIXEL_FORMAT_RGB888
#define LCD_COLOR_PIXEL_FORMAT_RGB888 LCD_COLOR_FMT_RGB888
#endif
#define WAVESHARE_LCD_DPI_CONFIG_COLOR_FORMAT(px_format) .in_color_format = px_format
#define WAVESHARE_LCD_DPI_CONFIG_DMA2D
#else
#define WAVESHARE_LCD_DPI_CONFIG_COLOR_FORMAT(px_format) .pixel_format = px_format
#define WAVESHARE_LCD_DPI_CONFIG_DMA2D .flags.use_dma2d = true,
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief LCD panel initialization commands.
 *
 */
typedef struct {
    int cmd;                /*<! The specific LCD command */
    const void *data;       /*<! Buffer that holds the command specific data */
    size_t data_bytes;      /*<! Size of `data` in memory, in bytes */
    unsigned int delay_ms;  /*<! Delay in milliseconds after this command */
} hx8394_lcd_init_cmd_t;

/**
 * @brief LCD panel vendor configuration.
 *
 * @note  This structure needs to be passed to the `vendor_config` field in `esp_lcd_panel_dev_config_t`.
 *
 */
typedef struct {
    const hx8394_lcd_init_cmd_t *init_cmds;         /*!< Pointer to initialization commands array. Set to NULL if using default commands.
                                                     *   The array should be declared as `static const` and positioned outside the function.
                                                     *   Please refer to `vendor_specific_init_default` in source file.
                                                     */
    uint16_t init_cmds_size;                        /*<! Number of commands in above array */
    struct {
        esp_lcd_dsi_bus_handle_t dsi_bus;               /*!< MIPI-DSI bus configuration */
        const esp_lcd_dpi_panel_config_t *dpi_config;   /*!< MIPI-DPI panel configuration */
        uint8_t  lane_num;
    } mipi_config;
} hx8394_vendor_config_t;

/**
 * @brief Create LCD panel for model HX8394
 *
 * @note  Vendor specific initialization can be different between manufacturers, should consult the LCD supplier for initialization sequence code.
 *
 * @param[in]  io LCD panel IO handle
 * @param[in]  panel_dev_config General panel device configuration
 * @param[out] ret_panel Returned LCD panel handle
 * @return
 *      - ESP_ERR_INVALID_ARG   if parameter is invalid
 *      - ESP_OK                on success
 *      - Otherwise             on fail
 */
esp_err_t esp_lcd_new_panel_hx8394(const esp_lcd_panel_io_handle_t io, const esp_lcd_panel_dev_config_t *panel_dev_config,
                                   esp_lcd_panel_handle_t *ret_panel);

/* Preserve the original bus rate for builds without component Kconfig. */
#ifdef CONFIG_ESP_LCD_HX8394_DSI_LANE_BITRATE_MBPS
#define HX8394_DSI_LANE_BITRATE_MBPS CONFIG_ESP_LCD_HX8394_DSI_LANE_BITRATE_MBPS
#else
#define HX8394_DSI_LANE_BITRATE_MBPS 700
#endif

/** @brief Two-lane MIPI DSI bus for the selected panel revision. */
#define HX8394_PANEL_BUS_DSI_2CH_CONFIG()                     \
    {                                                         \
        .bus_id = 0,                                          \
        .num_data_lanes = 2,                                  \
        .phy_clk_src = 0,                                     \
        .lane_bit_rate_mbps = HX8394_DSI_LANE_BITRATE_MBPS,   \
    }

/**
 * @brief MIPI DBI panel IO configuration structure
 *
 */
#define HX8394_PANEL_IO_DBI_CONFIG() \
    {                                 \
        .virtual_channel = 0,         \
        .lcd_cmd_bits = 8,            \
        .lcd_param_bits = 8,          \
    }

/**
 * @brief MIPI DPI configurations for the 720x1280 HX8394 panel revisions.
 *
 * refresh_rate = pixel_clock_hz / horizontal_total / vertical_total
 */
#define HX8394_720_1280_PANEL_V1_DPI_CONFIG(px_format)           \
    {                                                            \
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,             \
        .dpi_clock_freq_mhz = 58,                                \
        .virtual_channel = 0,                                    \
        WAVESHARE_LCD_DPI_CONFIG_COLOR_FORMAT(px_format),        \
        .num_fbs = 1,                                            \
        .video_timing = {                                        \
            .h_size = 720,                                       \
            .v_size = 1280,                                      \
            .hsync_back_porch = 20,                              \
            .hsync_pulse_width = 20,                             \
            .hsync_front_porch = 40,                             \
            .vsync_back_porch = 10,                              \
            .vsync_pulse_width = 4,                              \
            .vsync_front_porch = 24,                             \
        },                                                       \
        WAVESHARE_LCD_DPI_CONFIG_DMA2D                           \
    }

#define HX8394_720_1280_PANEL_V2_DPI_CONFIG(px_format)           \
    {                                                            \
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,             \
        .dpi_clock_freq_mhz = 65,                                \
        .virtual_channel = 0,                                    \
        WAVESHARE_LCD_DPI_CONFIG_COLOR_FORMAT(px_format),        \
        .num_fbs = 1,                                            \
        .video_timing = {                                        \
            .h_size = 720,                                       \
            .v_size = 1280,                                      \
            .hsync_back_porch = 30,                              \
            .hsync_pulse_width = 10,                             \
            .hsync_front_porch = 80,                             \
            .vsync_back_porch = 12,                              \
            .vsync_pulse_width = 6,                              \
            .vsync_front_porch = 6,                              \
        },                                                       \
        WAVESHARE_LCD_DPI_CONFIG_DMA2D                           \
    }

/** Select the panel timing configured in menuconfig. V1 is the default. */
#if CONFIG_ESP_LCD_HX8394_PANEL_V2
#define HX8394_720_1280_PANEL_DPI_CONFIG HX8394_720_1280_PANEL_V2_DPI_CONFIG
#else
#define HX8394_720_1280_PANEL_DPI_CONFIG HX8394_720_1280_PANEL_V1_DPI_CONFIG
#endif

/* Backward-compatible name used by existing applications and BSPs. */
#define HX8394_720_1280_PANEL_30HZ_DPI_CONFIG HX8394_720_1280_PANEL_DPI_CONFIG

#ifdef __cplusplus
}
#endif
#endif // SOC_MIPI_DSI_SUPPORTED
