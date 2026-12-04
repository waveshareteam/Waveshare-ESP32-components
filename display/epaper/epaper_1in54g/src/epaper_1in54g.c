/* SPDX-License-Identifier: MIT */
#include "epaper_1in54g.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

#if !SOC_GPSPI_SUPPORTED
#error "epaper_1in54g requires an ESP-IDF target with a general-purpose SPI host"
#endif

#define TRY(operation) do {                   \
    const esp_err_t result = (operation);      \
    if (result != ESP_OK) {                   \
        return result;                        \
    }                                         \
} while (0)

enum {
    CMD_PANEL_SETTING = 0x00,
    CMD_POWER_OFF = 0x02,
    CMD_POWER_ON = 0x04,
    CMD_BOOSTER = 0x06,
    CMD_DEEP_SLEEP = 0x07,
    CMD_WRITE_RAM = 0x10,
    CMD_REFRESH = 0x12,
    CMD_CLOCK = 0x30,
    CMD_OTP = 0x4d,
    CMD_DATA_INTERVAL = 0x50,
    CMD_RESOLUTION = 0x61,
    CMD_WAVEFORM = 0xe9,
    DEFAULT_SPI_HZ = 4000000,
    DEFAULT_TIMEOUT_MS = 35000,
};

struct epaper_1in54g {
    epaper_1in54g_config_t config;
    spi_device_handle_t spi;
    uint8_t *transfer;
    bool ready;
};

static void delay_ms(uint32_t milliseconds)
{
    vTaskDelay(pdMS_TO_TICKS(milliseconds) + 1);
}

static esp_err_t wait_idle(epaper_1in54g_handle_t panel)
{
    const int64_t deadline = esp_timer_get_time() +
                             (int64_t)panel->config.busy_timeout_ms * 1000;
    while (!gpio_get_level(panel->config.busy_gpio)) {
        if (esp_timer_get_time() >= deadline) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }
    return ESP_OK;
}

static esp_err_t write_bytes(epaper_1in54g_handle_t panel, bool data,
                             const uint8_t *bytes, size_t size)
{
    TRY(gpio_set_level(panel->config.dc_gpio, data));
    spi_transaction_t transaction = { .length = size * 8 };
    if (size <= sizeof(transaction.tx_data)) {
        transaction.flags = SPI_TRANS_USE_TXDATA;
        memcpy(transaction.tx_data, bytes, size);
    } else {
        transaction.tx_buffer = bytes;
    }
    return spi_device_polling_transmit(panel->spi, &transaction);
}

static esp_err_t command(epaper_1in54g_handle_t panel, uint8_t opcode,
                         const uint8_t *arguments, size_t size)
{
    TRY(write_bytes(panel, false, &opcode, 1));
    if (size == 0) {
        return ESP_OK;
    }
    memcpy(panel->transfer, arguments, size);
    return write_bytes(panel, true, panel->transfer, size);
}

static esp_err_t run_command(epaper_1in54g_handle_t panel, uint8_t opcode,
                             const uint8_t *arguments, size_t size)
{
    TRY(command(panel, opcode, arguments, size));
    /* Allow for BUSY assertion after the command before checking for idle. */
    delay_ms(100);
    return wait_idle(panel);
}

static esp_err_t configure_panel(epaper_1in54g_handle_t panel)
{
    TRY(gpio_set_level(panel->config.reset_gpio, 1));
    delay_ms(200);
    TRY(gpio_set_level(panel->config.reset_gpio, 0));
    esp_rom_delay_us(2000);
    TRY(gpio_set_level(panel->config.reset_gpio, 1));
    delay_ms(200);
    TRY(wait_idle(panel));

    /* Register values follow Waveshare's full-refresh sequence for this panel. */
    const uint8_t otp = 0x78;
    const uint8_t settings[] = { 0x0f, 0x29 };
    const uint8_t booster[] = { 0x0d, 0x12, 0x30, 0x20, 0x19, 0x2a, 0x22 };
    const uint8_t data_interval = 0x37;
    const uint8_t resolution[] = { 0, EPAPER_1IN54G_WIDTH, 0, EPAPER_1IN54G_HEIGHT };
    const uint8_t waveform = 0x01;
    const uint8_t clock = 0x08;
    TRY(command(panel, CMD_OTP, &otp, 1));
    TRY(command(panel, CMD_PANEL_SETTING, settings, sizeof(settings)));
    TRY(command(panel, CMD_BOOSTER, booster, sizeof(booster)));
    TRY(command(panel, CMD_DATA_INTERVAL, &data_interval, 1));
    TRY(command(panel, CMD_RESOLUTION, resolution, sizeof(resolution)));
    TRY(command(panel, CMD_WAVEFORM, &waveform, 1));
    TRY(command(panel, CMD_CLOCK, &clock, 1));
    return run_command(panel, CMD_POWER_ON, NULL, 0);
}

static esp_err_t update(epaper_1in54g_handle_t panel, const uint8_t *frame, uint8_t fill)
{
    /* Any failed write or refresh leaves the controller state uncertain. */
    panel->ready = false;
    TRY(wait_idle(panel));
    TRY(command(panel, CMD_WRITE_RAM, NULL, 0));
    if (!frame) {
        memset(panel->transfer, fill, EPAPER_1IN54G_TRANSFER_BYTES);
    }
    _Static_assert(EPAPER_1IN54G_FRAME_BYTES % EPAPER_1IN54G_TRANSFER_BYTES == 0,
                   "SPI chunks must divide a frame");
    for (size_t offset = 0; offset < EPAPER_1IN54G_FRAME_BYTES;
         offset += EPAPER_1IN54G_TRANSFER_BYTES) {
        if (frame) {
            memcpy(panel->transfer, frame + offset, EPAPER_1IN54G_TRANSFER_BYTES);
        }
        TRY(write_bytes(panel, true, panel->transfer, EPAPER_1IN54G_TRANSFER_BYTES));
    }
    const uint8_t refresh = 0x00;
    TRY(run_command(panel, CMD_REFRESH, &refresh, 1));
    panel->ready = true;
    return ESP_OK;
}

static bool pins_valid(const epaper_1in54g_config_t *config)
{
    const gpio_num_t pins[] = { config->cs_gpio, config->dc_gpio,
                                config->reset_gpio, config->busy_gpio };
    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
        if (!GPIO_IS_VALID_GPIO(pins[i]) || (i < 3 && !GPIO_IS_VALID_OUTPUT_GPIO(pins[i]))) {
            return false;
        }
        for (size_t j = 0; j < i; ++j) {
            if (pins[i] == pins[j]) {
                return false;
            }
        }
    }
    return true;
}

esp_err_t epaper_1in54g_new(const epaper_1in54g_config_t *config, epaper_1in54g_handle_t *out)
{
    if (!out) {
        return ESP_ERR_INVALID_ARG;
    }
    *out = NULL;
    if (!config || config->spi_host <= SPI1_HOST || config->spi_host >= SPI_HOST_MAX ||
        config->spi_clock_hz > DEFAULT_SPI_HZ || !pins_valid(config)) {
        return ESP_ERR_INVALID_ARG;
    }

    epaper_1in54g_handle_t panel = calloc(1, sizeof(*panel));
    if (!panel) {
        return ESP_ERR_NO_MEM;
    }
    panel->transfer = heap_caps_malloc(EPAPER_1IN54G_TRANSFER_BYTES, MALLOC_CAP_DMA);
    if (!panel->transfer) {
        free(panel);
        return ESP_ERR_NO_MEM;
    }
    panel->config = *config;
    if (panel->config.busy_timeout_ms == 0) {
        panel->config.busy_timeout_ms = DEFAULT_TIMEOUT_MS;
    }

    const gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << config->dc_gpio) | (1ULL << config->reset_gpio),
        .mode = GPIO_MODE_OUTPUT,
    };
    const gpio_config_t input = {
        .pin_bit_mask = 1ULL << config->busy_gpio,
        .mode = GPIO_MODE_INPUT,
    };
    const spi_device_interface_config_t device = {
        .mode = 0,
        .clock_speed_hz = config->spi_clock_hz ? config->spi_clock_hz : DEFAULT_SPI_HZ,
        .spics_io_num = config->cs_gpio,
        .queue_size = 1,
    };
    esp_err_t result = gpio_config(&outputs);
    if (result == ESP_OK) {
        result = gpio_config(&input);
    }
    if (result == ESP_OK) {
        result = spi_bus_add_device(config->spi_host, &device, &panel->spi);
    }
    if (result != ESP_OK) {
        gpio_reset_pin(config->dc_gpio);
        gpio_reset_pin(config->reset_gpio);
        gpio_reset_pin(config->busy_gpio);
        free(panel->transfer);
        free(panel);
        return result;
    }
    *out = panel;
    return ESP_OK;
}

esp_err_t epaper_1in54g_init(epaper_1in54g_handle_t panel)
{
    if (!panel) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->ready = false;
    TRY(configure_panel(panel));
    panel->ready = true;
    return ESP_OK;
}

esp_err_t epaper_1in54g_refresh(epaper_1in54g_handle_t panel, const uint8_t *frame, size_t size)
{
    if (!panel || !frame) {
        return ESP_ERR_INVALID_ARG;
    }
    if (size != EPAPER_1IN54G_FRAME_BYTES) {
        return ESP_ERR_INVALID_SIZE;
    }
    return panel->ready ? update(panel, frame, 0) : ESP_ERR_INVALID_STATE;
}

esp_err_t epaper_1in54g_clear(epaper_1in54g_handle_t panel, epaper_1in54g_color_t color)
{
    if (!panel || (unsigned)color > EPAPER_1IN54G_RED) {
        return ESP_ERR_INVALID_ARG;
    }
    return panel->ready ? update(panel, NULL, (uint8_t)(color * 0x55)) : ESP_ERR_INVALID_STATE;
}

esp_err_t epaper_1in54g_sleep(epaper_1in54g_handle_t panel)
{
    if (!panel) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!panel->ready) {
        return ESP_ERR_INVALID_STATE;
    }
    panel->ready = false;
    const uint8_t power_off = 0x00;
    const uint8_t sleep_key = 0xa5;
    TRY(run_command(panel, CMD_POWER_OFF, &power_off, 1));
    return command(panel, CMD_DEEP_SLEEP, &sleep_key, 1);
}

esp_err_t epaper_1in54g_del(epaper_1in54g_handle_t panel)
{
    if (!panel) {
        return ESP_ERR_INVALID_ARG;
    }
    TRY(spi_bus_remove_device(panel->spi));
    gpio_reset_pin(panel->config.dc_gpio);
    gpio_reset_pin(panel->config.reset_gpio);
    gpio_reset_pin(panel->config.busy_gpio);
    free(panel->transfer);
    free(panel);
    return ESP_OK;
}
