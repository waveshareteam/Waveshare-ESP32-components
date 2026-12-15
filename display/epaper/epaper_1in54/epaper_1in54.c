#include "epaper_1in54.h"

#include <stdlib.h>
#include <string.h>

#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TRY(operation) do {                  \
    esp_err_t result = (operation);          \
    if (result != ESP_OK) {                  \
        return result;                       \
    }                                        \
} while (0)

enum {
    CMD_DRIVER_OUTPUT = 0x01,
    CMD_DEEP_SLEEP = 0x10,
    CMD_DATA_ENTRY = 0x11,
    CMD_RESET = 0x12,
    CMD_TEMPERATURE_SOURCE = 0x18,
    CMD_MASTER_ACTIVATE = 0x20,
    CMD_UPDATE_CONTROL = 0x22,
    CMD_WRITE_BW_RAM = 0x24,
    CMD_WRITE_REFERENCE_RAM = 0x26,
    CMD_BORDER_WAVEFORM = 0x3c,
    CMD_X_WINDOW = 0x44,
    CMD_Y_WINDOW = 0x45,
    CMD_X_ADDRESS = 0x4e,
    CMD_Y_ADDRESS = 0x4f,
};

enum {
    BORDER_FULL = 0x01,
    BORDER_PARTIAL = 0x80,
    UPDATE_POWER_OFF = 0x83,
    UPDATE_LOAD_FULL_WAVEFORM = 0xb1,
    UPDATE_FULL = 0xc7,
    UPDATE_PARTIAL = 0xfc,
};

_Static_assert(EPAPER_1IN54_FRAME_BYTES % EPAPER_1IN54_TRANSFER_BYTES == 0,
               "The transfer size must divide a frame.");

struct epaper_1in54 {
    epaper_1in54_config_t config;
    spi_device_handle_t spi;
    uint8_t *transfer;
    bool ready;
    bool has_reference;
    bool partial_waveform_loaded;
};

static void delay_ms(uint32_t milliseconds)
{
    vTaskDelay(pdMS_TO_TICKS(milliseconds) + 1);
}

static esp_err_t wait_idle(epaper_1in54_handle_t panel)
{
    const int64_t deadline = esp_timer_get_time() +
                             (int64_t)panel->config.busy_timeout_ms * 1000;
    while (gpio_get_level(panel->config.busy_gpio)) {
        if (esp_timer_get_time() >= deadline) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }
    return ESP_OK;
}

static esp_err_t write_bytes(epaper_1in54_handle_t panel, bool data,
                             const uint8_t *bytes, size_t length)
{
    TRY(gpio_set_level(panel->config.dc_gpio, data));
    spi_transaction_t transaction = { .length = length * 8 };
    if (length <= sizeof(transaction.tx_data)) {
        transaction.flags = SPI_TRANS_USE_TXDATA;
        memcpy(transaction.tx_data, bytes, length);
    } else {
        transaction.tx_buffer = bytes;
    }
    return spi_device_polling_transmit(panel->spi, &transaction);
}

static esp_err_t command(epaper_1in54_handle_t panel, uint8_t opcode,
                         const uint8_t *arguments, size_t length)
{
    TRY(write_bytes(panel, false, &opcode, 1));
    return length ? write_bytes(panel, true, arguments, length) : ESP_OK;
}

static esp_err_t activate(epaper_1in54_handle_t panel, uint8_t command_byte)
{
    TRY(command(panel, command_byte, NULL, 0));
    /* Allow the controller to assert BUSY before sampling it. */
    delay_ms(10);
    return wait_idle(panel);
}

static uint8_t ram_y(epaper_1in54_handle_t panel, uint16_t y)
{
    return panel->config.mirror_y ? y : EPAPER_1IN54_HEIGHT - 1 - y;
}

static esp_err_t set_window(epaper_1in54_handle_t panel, uint16_t x, uint16_t y,
                            uint16_t width, uint16_t height)
{
    const uint8_t x_range[] = { x / 8, (x + width - 1) / 8 };
    const uint8_t y_range[] = { ram_y(panel, y), 0, ram_y(panel, y + height - 1), 0 };
    TRY(command(panel, CMD_X_WINDOW, x_range, sizeof(x_range)));
    return command(panel, CMD_Y_WINDOW, y_range, sizeof(y_range));
}

static esp_err_t set_cursor(epaper_1in54_handle_t panel, uint16_t x, uint16_t y)
{
    const uint8_t column = x / 8;
    const uint8_t row[] = { ram_y(panel, y), 0 };
    TRY(command(panel, CMD_X_ADDRESS, &column, sizeof(column)));
    return command(panel, CMD_Y_ADDRESS, row, sizeof(row));
}

static esp_err_t run_update(epaper_1in54_handle_t panel, uint8_t update)
{
    TRY(command(panel, CMD_UPDATE_CONTROL, &update, 1));
    return activate(panel, CMD_MASTER_ACTIVATE);
}

static esp_err_t configure_panel(epaper_1in54_handle_t panel)
{
    TRY(gpio_set_level(panel->config.reset_gpio, 1));
    delay_ms(20);
    TRY(gpio_set_level(panel->config.reset_gpio, 0));
    esp_rom_delay_us(2000);
    TRY(gpio_set_level(panel->config.reset_gpio, 1));
    delay_ms(20);
    TRY(wait_idle(panel));
    TRY(activate(panel, CMD_RESET));

    static const uint8_t output[] = { EPAPER_1IN54_HEIGHT - 1, 0, 0 };
    /* Advance X first in both orientations, then step Y in the matching direction. */
    const uint8_t data_entry = panel->config.mirror_y ? 0x03 : 0x01;
    const uint8_t border = BORDER_FULL;
    const uint8_t internal_temperature_sensor = 0x80;
    TRY(command(panel, CMD_DRIVER_OUTPUT, output, sizeof(output)));
    TRY(command(panel, CMD_DATA_ENTRY, &data_entry, 1));
    TRY(set_window(panel, 0, 0, EPAPER_1IN54_WIDTH, EPAPER_1IN54_HEIGHT));
    TRY(command(panel, CMD_BORDER_WAVEFORM, &border, 1));
    TRY(command(panel, CMD_TEMPERATURE_SOURCE, &internal_temperature_sensor, 1));
    return run_update(panel, UPDATE_LOAD_FULL_WAVEFORM);
}

static esp_err_t write_plane(epaper_1in54_handle_t panel, uint8_t opcode,
                             const uint8_t *frame, size_t size, uint8_t fill)
{
    TRY(command(panel, opcode, NULL, 0));
    if (!frame) {
        memset(panel->transfer, fill, EPAPER_1IN54_TRANSFER_BYTES);
    }

    for (size_t offset = 0; offset < size; offset += EPAPER_1IN54_TRANSFER_BYTES) {
        const size_t remaining = size - offset;
        const size_t length = remaining < EPAPER_1IN54_TRANSFER_BYTES
                            ? remaining : EPAPER_1IN54_TRANSFER_BYTES;
        if (frame) {
            memcpy(panel->transfer, frame + offset, length);
        }
        TRY(write_bytes(panel, true, panel->transfer, length));
    }
    return ESP_OK;
}

static esp_err_t refresh_full(epaper_1in54_handle_t panel, const uint8_t *frame,
                              uint8_t fill)
{
    if (!panel) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!panel->ready) {
        return ESP_ERR_INVALID_STATE;
    }
    panel->ready = false;
    TRY(wait_idle(panel));
    if (panel->partial_waveform_loaded) {
        const uint8_t border = BORDER_FULL;
        TRY(command(panel, CMD_BORDER_WAVEFORM, &border, 1));
        TRY(run_update(panel, UPDATE_LOAD_FULL_WAVEFORM));
    }

    TRY(set_window(panel, 0, 0, EPAPER_1IN54_WIDTH, EPAPER_1IN54_HEIGHT));
    TRY(set_cursor(panel, 0, 0));
    TRY(write_plane(panel, CMD_WRITE_BW_RAM, frame, EPAPER_1IN54_FRAME_BYTES, fill));
    TRY(set_cursor(panel, 0, 0));
    TRY(write_plane(panel, CMD_WRITE_REFERENCE_RAM, frame, EPAPER_1IN54_FRAME_BYTES, fill));
    TRY(run_update(panel, UPDATE_FULL));
    panel->partial_waveform_loaded = false;
    panel->has_reference = true;
    panel->ready = true;
    return ESP_OK;
}

static esp_err_t configure_pins(const epaper_1in54_config_t *config)
{
    const gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << config->dc_gpio) | (1ULL << config->reset_gpio),
        .mode = GPIO_MODE_OUTPUT,
    };
    const gpio_config_t input = {
        .pin_bit_mask = 1ULL << config->busy_gpio,
        .mode = GPIO_MODE_INPUT,
    };
    TRY(gpio_set_level(config->reset_gpio, 1));
    TRY(gpio_set_level(config->dc_gpio, 0));
    TRY(gpio_config(&outputs));
    return gpio_config(&input);
}

static bool valid_config(const epaper_1in54_config_t *config)
{
    if (!config || config->clock_hz < 0 || config->clock_hz > 5000000) {
        return false;
    }
    const gpio_num_t outputs[] = { config->cs_gpio, config->dc_gpio, config->reset_gpio };
    if (!GPIO_IS_VALID_GPIO(config->busy_gpio)) {
        return false;
    }
    for (size_t i = 0; i < sizeof(outputs) / sizeof(outputs[0]); ++i) {
        if (!GPIO_IS_VALID_OUTPUT_GPIO(outputs[i]) || outputs[i] == config->busy_gpio) {
            return false;
        }
        for (size_t j = 0; j < i; ++j) {
            if (outputs[i] == outputs[j]) {
                return false;
            }
        }
    }
    return true;
}

esp_err_t epaper_1in54_new(const epaper_1in54_config_t *config, epaper_1in54_handle_t *out_panel)
{
    if (!out_panel) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_panel = NULL;
    if (!valid_config(config)) {
        return ESP_ERR_INVALID_ARG;
    }
    epaper_1in54_handle_t panel = calloc(1, sizeof(*panel));
    if (!panel) {
        return ESP_ERR_NO_MEM;
    }
    panel->config = *config;
    if (panel->config.busy_timeout_ms == 0) {
        panel->config.busy_timeout_ms = 10000;
    }
    const spi_device_interface_config_t device = {
        .clock_speed_hz = config->clock_hz ? config->clock_hz : 4000000,
        .mode = 0,
        .spics_io_num = config->cs_gpio,
        .queue_size = 1,
        .flags = SPI_DEVICE_HALFDUPLEX,
        .cs_ena_pretrans = 1,
        .cs_ena_posttrans = 1,
    };
    esp_err_t result = spi_bus_add_device(config->spi_host, &device, &panel->spi);
    if (result != ESP_OK) {
        free(panel);
        return result;
    }
    /* ESP-IDF sets up the SPI master context when the first device is added. */
    size_t max_transfer = 0;
    result = spi_bus_get_max_transaction_len(config->spi_host, &max_transfer);
    if (result == ESP_OK && max_transfer < EPAPER_1IN54_TRANSFER_BYTES) {
        result = ESP_ERR_INVALID_ARG;
    }
    if (result == ESP_OK) {
        panel->transfer = spi_bus_dma_memory_alloc(config->spi_host, EPAPER_1IN54_TRANSFER_BYTES, 0);
        if (!panel->transfer) {
            result = ESP_ERR_NO_MEM;
        }
    }
    if (result == ESP_OK) {
        result = configure_pins(config);
        if (result != ESP_OK) {
            gpio_reset_pin(config->dc_gpio);
            gpio_reset_pin(config->reset_gpio);
            gpio_reset_pin(config->busy_gpio);
        }
    }
    if (result != ESP_OK) {
        spi_bus_remove_device(panel->spi);
        gpio_reset_pin(config->cs_gpio);
        free(panel->transfer);
        free(panel);
        return result;
    }

    *out_panel = panel;
    return ESP_OK;
}

esp_err_t epaper_1in54_init(epaper_1in54_handle_t panel)
{
    if (!panel) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->ready = false;
    panel->has_reference = false;
    panel->partial_waveform_loaded = false;
    TRY(configure_panel(panel));
    panel->ready = true;
    return ESP_OK;
}

esp_err_t epaper_1in54_display(epaper_1in54_handle_t panel, const uint8_t *frame, size_t size)
{
    if (!frame || size != EPAPER_1IN54_FRAME_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    return refresh_full(panel, frame, 0);
}

esp_err_t epaper_1in54_display_fast(epaper_1in54_handle_t panel, const uint8_t *frame, size_t size)
{
    return epaper_1in54_display_partial(panel, 0, 0, EPAPER_1IN54_WIDTH, EPAPER_1IN54_HEIGHT,
                                       frame, size);
}

esp_err_t epaper_1in54_display_partial(epaper_1in54_handle_t panel, uint16_t x, uint16_t y,
                                      uint16_t width, uint16_t height, const uint8_t *pixels, size_t size)
{
    if (!panel || !pixels || width == 0 || height == 0 ||
            x % 8 != 0 || width % 8 != 0 ||
            x + width > EPAPER_1IN54_WIDTH || y + height > EPAPER_1IN54_HEIGHT ||
            size != (size_t)(width / 8) * height) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!panel->ready || !panel->has_reference) {
        return ESP_ERR_INVALID_STATE;
    }

    panel->ready = false;
    TRY(wait_idle(panel));
    const uint8_t border = BORDER_PARTIAL;
    TRY(command(panel, CMD_BORDER_WAVEFORM, &border, 1));
    TRY(set_window(panel, x, y, width, height));
    TRY(set_cursor(panel, x, y));
    TRY(write_plane(panel, CMD_WRITE_BW_RAM, pixels, size, 0));
    TRY(set_cursor(panel, x, y));
    TRY(run_update(panel, UPDATE_PARTIAL));
    /* OTP mode 2 leaves the analog supply on. Turn it off before returning. */
    TRY(run_update(panel, UPDATE_POWER_OFF));

    /* Keep the previous image current for the next differential update. */
    TRY(set_cursor(panel, x, y));
    TRY(write_plane(panel, CMD_WRITE_REFERENCE_RAM, pixels, size, 0));
    panel->partial_waveform_loaded = true;
    panel->ready = true;
    return ESP_OK;
}

esp_err_t epaper_1in54_clear(epaper_1in54_handle_t panel, bool white)
{
    return refresh_full(panel, NULL, white ? 0xff : 0);
}

esp_err_t epaper_1in54_sleep(epaper_1in54_handle_t panel)
{
    if (!panel) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!panel->ready) {
        return ESP_ERR_INVALID_STATE;
    }
    panel->ready = false;
    TRY(wait_idle(panel));
    const uint8_t deep_sleep_mode_1 = 0x01;
    TRY(command(panel, CMD_DEEP_SLEEP, &deep_sleep_mode_1, 1));
    delay_ms(100);
    return ESP_OK;
}

esp_err_t epaper_1in54_del(epaper_1in54_handle_t panel)
{
    if (!panel) {
        return ESP_ERR_INVALID_ARG;
    }
    TRY(spi_bus_remove_device(panel->spi));
    gpio_reset_pin(panel->config.cs_gpio);
    gpio_reset_pin(panel->config.dc_gpio);
    gpio_reset_pin(panel->config.reset_gpio);
    gpio_reset_pin(panel->config.busy_gpio);
    free(panel->transfer);
    free(panel);
    return ESP_OK;
}
