#include "epaper_3in97.h"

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
    CMD_BOOSTER_SOFT_START = 0x0c,
    CMD_DEEP_SLEEP = 0x10,
    CMD_DATA_ENTRY = 0x11,
    CMD_RESET = 0x12,
    CMD_TEMPERATURE_SOURCE = 0x18,
    CMD_TEMPERATURE_WRITE = 0x1a,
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
    UPDATE_FULL = 0xf7,
    UPDATE_FAST = 0xd7,
    UPDATE_PARTIAL = 0xff,
};

struct epaper_3in97 {
    epaper_3in97_config_t config;
    spi_device_handle_t spi;
    uint8_t *transfer;
    uint8_t update_mode;
    bool ready;
    bool has_reference;
};

static void delay_ms(uint32_t milliseconds)
{
    vTaskDelay(pdMS_TO_TICKS(milliseconds) + 1);
}

static esp_err_t wait_idle(epaper_3in97_handle_t panel)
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

static esp_err_t write_bytes(epaper_3in97_handle_t panel, bool data,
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

static esp_err_t command(epaper_3in97_handle_t panel, uint8_t opcode,
                         const uint8_t *arguments, size_t length)
{
    TRY(write_bytes(panel, false, &opcode, 1));
    return length ? write_bytes(panel, true, arguments, length) : ESP_OK;
}

static esp_err_t activate(epaper_3in97_handle_t panel, uint8_t command_byte)
{
    TRY(command(panel, command_byte, NULL, 0));
    /* Allow the controller to assert BUSY before sampling it. */
    delay_ms(10);
    return wait_idle(panel);
}

static esp_err_t set_cursor(epaper_3in97_handle_t panel, uint16_t x, uint16_t y)
{
    const uint8_t x_address[] = { x & 0xff, x >> 8 };
    const uint8_t y_address[] = { y & 0xff, y >> 8 };
    TRY(command(panel, CMD_X_ADDRESS, x_address, sizeof(x_address)));
    return command(panel, CMD_Y_ADDRESS, y_address, sizeof(y_address));
}

static esp_err_t reset_panel(epaper_3in97_handle_t panel)
{
    TRY(gpio_set_level(panel->config.reset_gpio, 1));
    delay_ms(20);
    TRY(gpio_set_level(panel->config.reset_gpio, 0));
    esp_rom_delay_us(2000);
    TRY(gpio_set_level(panel->config.reset_gpio, 1));
    delay_ms(20);
    return wait_idle(panel);
}

static esp_err_t configure_panel(epaper_3in97_handle_t panel)
{
    TRY(reset_panel(panel));
    TRY(activate(panel, CMD_RESET));

    /* Register values follow Waveshare's 3.97-inch full-refresh sequence. */
    static const uint8_t booster[] = { 0xae, 0xc7, 0xc3, 0xc0, 0x80 };
    static const uint8_t output[] = { (EPAPER_3IN97_HEIGHT - 1) & 0xff,
                                      (EPAPER_3IN97_HEIGHT - 1) >> 8, 0x02 };
    static const uint8_t x_range[] = { 0, 0, (EPAPER_3IN97_WIDTH - 1) & 0xff,
                                      (EPAPER_3IN97_WIDTH - 1) >> 8 };
    static const uint8_t y_range[] = { (EPAPER_3IN97_HEIGHT - 1) & 0xff,
                                      (EPAPER_3IN97_HEIGHT - 1) >> 8, 0, 0 };
    const uint8_t x_increment_y_decrement = 0x01;
    const uint8_t border = 0x01;
    const uint8_t internal_temperature_sensor = 0x80;
    TRY(command(panel, CMD_TEMPERATURE_SOURCE, &internal_temperature_sensor, 1));
    memcpy(panel->transfer, booster, sizeof(booster));
    TRY(command(panel, CMD_BOOSTER_SOFT_START, panel->transfer, sizeof(booster)));
    TRY(command(panel, CMD_DRIVER_OUTPUT, output, sizeof(output)));
    TRY(command(panel, CMD_BORDER_WAVEFORM, &border, 1));
    TRY(command(panel, CMD_DATA_ENTRY, &x_increment_y_decrement, 1));
    TRY(command(panel, CMD_X_WINDOW, x_range, sizeof(x_range)));
    TRY(command(panel, CMD_Y_WINDOW, y_range, sizeof(y_range)));
    return set_cursor(panel, 0, 0);
}

static esp_err_t write_plane(epaper_3in97_handle_t panel, uint8_t opcode,
                            const uint8_t *frame, size_t size, uint8_t fill)
{
    TRY(command(panel, opcode, NULL, 0));
    if (!frame) {
        memset(panel->transfer, fill, EPAPER_3IN97_TRANSFER_BYTES);
    }

    for (size_t offset = 0; offset < size; offset += EPAPER_3IN97_TRANSFER_BYTES) {
        const size_t remaining = size - offset;
        const size_t length = remaining < EPAPER_3IN97_TRANSFER_BYTES
                            ? remaining : EPAPER_3IN97_TRANSFER_BYTES;
        if (frame) {
            memcpy(panel->transfer, frame + offset, length);
        }
        TRY(write_bytes(panel, true, panel->transfer, length));
    }
    return ESP_OK;
}

static esp_err_t run_update(epaper_3in97_handle_t panel, uint8_t update_mode)
{
    TRY(command(panel, CMD_UPDATE_CONTROL, &update_mode, 1));
    return activate(panel, CMD_MASTER_ACTIVATE);
}

static esp_err_t refresh_full(epaper_3in97_handle_t panel, const uint8_t *frame,
                              uint8_t fill, uint8_t update_mode)
{
    if (!panel) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!panel->ready) {
        return ESP_ERR_INVALID_STATE;
    }
    panel->ready = false;
    TRY(wait_idle(panel));
    if (panel->update_mode != update_mode) {
        TRY(configure_panel(panel));
        if (update_mode == UPDATE_FAST) {
            const uint8_t fast_otp_temperature = 0x6a;
            TRY(command(panel, CMD_TEMPERATURE_WRITE, &fast_otp_temperature, 1));
        }
    }
    TRY(set_cursor(panel, 0, 0));
    TRY(write_plane(panel, CMD_WRITE_BW_RAM, frame, EPAPER_3IN97_FRAME_BYTES, fill));
    TRY(set_cursor(panel, 0, 0));
    TRY(write_plane(panel, CMD_WRITE_REFERENCE_RAM, frame, EPAPER_3IN97_FRAME_BYTES, fill));
    TRY(run_update(panel, update_mode));
    panel->update_mode = update_mode;
    panel->has_reference = true;
    panel->ready = true;
    return ESP_OK;
}

static esp_err_t configure_partial_window(epaper_3in97_handle_t panel, uint16_t x, uint16_t y,
                                          uint16_t width, uint16_t height)
{
    /* The X address identifies a packed byte by its first pixel. */
    const uint16_t last_x = x + width - 8;
    const uint16_t last_y = y + height - 1;
    const uint8_t x_range[] = { x & 0xff, x >> 8, last_x & 0xff, last_x >> 8 };
    const uint8_t y_range[] = { y & 0xff, y >> 8, last_y & 0xff, last_y >> 8 };
    const uint8_t partial_border = 0x80;
    const uint8_t internal_temperature_sensor = 0x80;
    const uint8_t x_and_y_increment = 0x03;
    /* Follow Waveshare's hardware reset between partial updates to retain the RAM image. */
    TRY(reset_panel(panel));
    TRY(command(panel, CMD_TEMPERATURE_SOURCE, &internal_temperature_sensor, 1));
    TRY(command(panel, CMD_BORDER_WAVEFORM, &partial_border, 1));
    TRY(command(panel, CMD_DATA_ENTRY, &x_and_y_increment, 1));
    TRY(command(panel, CMD_X_WINDOW, x_range, sizeof(x_range)));
    return command(panel, CMD_Y_WINDOW, y_range, sizeof(y_range));
}

static esp_err_t configure_pins(const epaper_3in97_config_t *config)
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

static bool valid_config(const epaper_3in97_config_t *config)
{
    if (!config || config->clock_hz < 0 || config->clock_hz > 10000000) {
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

esp_err_t epaper_3in97_new(const epaper_3in97_config_t *config, epaper_3in97_handle_t *out_panel)
{
    if (!out_panel) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_panel = NULL;
    if (!valid_config(config)) {
        return ESP_ERR_INVALID_ARG;
    }
    epaper_3in97_handle_t panel = calloc(1, sizeof(*panel));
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
    if (result == ESP_OK && max_transfer < EPAPER_3IN97_TRANSFER_BYTES) {
        result = ESP_ERR_INVALID_ARG;
    }
    if (result == ESP_OK) {
        panel->transfer = spi_bus_dma_memory_alloc(config->spi_host, EPAPER_3IN97_TRANSFER_BYTES, 0);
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

esp_err_t epaper_3in97_init(epaper_3in97_handle_t panel)
{
    if (!panel) {
        return ESP_ERR_INVALID_ARG;
    }
    panel->ready = false;
    panel->has_reference = false;
    TRY(configure_panel(panel));
    panel->update_mode = UPDATE_FULL;
    panel->ready = true;
    return ESP_OK;
}

esp_err_t epaper_3in97_display(epaper_3in97_handle_t panel, const uint8_t *frame, size_t size)
{
    if (!frame || size != EPAPER_3IN97_FRAME_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    return refresh_full(panel, frame, 0, UPDATE_FULL);
}

esp_err_t epaper_3in97_display_fast(epaper_3in97_handle_t panel, const uint8_t *frame, size_t size)
{
    if (!frame || size != EPAPER_3IN97_FRAME_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    return refresh_full(panel, frame, 0, UPDATE_FAST);
}

esp_err_t epaper_3in97_display_partial(epaper_3in97_handle_t panel, uint16_t x, uint16_t y,
                                      uint16_t width, uint16_t height, const uint8_t *pixels, size_t size)
{
    if (!panel || !pixels || width == 0 || height == 0 ||
            x % 8 != 0 || width % 8 != 0 ||
            x + width > EPAPER_3IN97_WIDTH || y + height > EPAPER_3IN97_HEIGHT ||
            size != (size_t)(width / 8) * height) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!panel->ready || !panel->has_reference) {
        return ESP_ERR_INVALID_STATE;
    }

    panel->ready = false;
    TRY(wait_idle(panel));
    TRY(configure_partial_window(panel, x, y, width, height));
    TRY(set_cursor(panel, x, y));
    TRY(write_plane(panel, CMD_WRITE_BW_RAM, pixels, size, 0));
    TRY(run_update(panel, UPDATE_PARTIAL));
    /* Synchronize both RAM planes for the next partial refresh. */
    TRY(set_cursor(panel, x, y));
    TRY(write_plane(panel, CMD_WRITE_REFERENCE_RAM, pixels, size, 0));
    TRY(set_cursor(panel, x, y));
    TRY(write_plane(panel, CMD_WRITE_BW_RAM, pixels, size, 0));
    panel->update_mode = UPDATE_PARTIAL;
    panel->ready = true;
    return ESP_OK;
}

esp_err_t epaper_3in97_clear(epaper_3in97_handle_t panel, bool white)
{
    return refresh_full(panel, NULL, white ? 0xff : 0, UPDATE_FULL);
}

esp_err_t epaper_3in97_sleep(epaper_3in97_handle_t panel)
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

esp_err_t epaper_3in97_del(epaper_3in97_handle_t panel)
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
