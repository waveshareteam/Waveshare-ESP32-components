#include "pcf85063a.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "PCF85063A";

static uint8_t decToBcd(int val);
static int bcdToDec(uint8_t val);

esp_err_t pcf85063a_init(pcf85063a_dev_t *dev, i2c_master_bus_handle_t bus_handle, uint8_t i2c_addr) {
    if (!dev || !bus_handle) return ESP_ERR_INVALID_ARG;
    
    dev->bus_handle = bus_handle;

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = i2c_addr,
        .scl_speed_hz = 400000,
        .scl_wait_us = 0,
        .flags.disable_ack_check = false
    };
    
    esp_err_t ret = i2c_master_bus_add_device(bus_handle, &dev_config, &dev->dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add I2C device");
        return ret;
    }
    
    uint8_t buf[2] = {PCF85063A_RTC_CTRL_1_ADDR, PCF85063A_RTC_CTRL_1_DEFAULT | PCF85063A_RTC_CTRL_1_CAP_SEL};
    ret = pcf85063a_write_register(dev, buf, 2);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = pcf85063a_set_offset(dev, PCF85063A_DEFAULT_OFFSET, PCF85063A_DEFAULT_OFFSET_MODE);

    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "PCF85063A initialized successfully");
    }
    return ret;
}

esp_err_t pcf85063a_reset(pcf85063a_dev_t *dev) {
    if (!dev ) return ESP_ERR_INVALID_ARG;
    
    uint8_t buf[2] = {PCF85063A_RTC_CTRL_1_ADDR, 
                        PCF85063A_RTC_CTRL_1_DEFAULT | \
                        PCF85063A_RTC_CTRL_1_CAP_SEL | \
                        PCF85063A_RTC_CTRL_1_SR};
    esp_err_t ret = pcf85063a_write_register(dev, buf, 2);
    if (ret != ESP_OK) {
        return ret;
    }

    return pcf85063a_set_offset(dev, PCF85063A_DEFAULT_OFFSET, PCF85063A_DEFAULT_OFFSET_MODE);
}

esp_err_t pcf85063a_set_time(pcf85063a_dev_t *dev, pcf85063a_datetime_t time) {
    if (!dev ) return ESP_ERR_INVALID_ARG;
    
    uint8_t buf[4] = {PCF85063A_RTC_SECOND_ADDR,
					  decToBcd(time.sec),
					  decToBcd(time.min),
					  decToBcd(time.hour)};
    return pcf85063a_write_register(dev, buf, 4);
}

esp_err_t pcf85063a_set_date(pcf85063a_dev_t *dev, pcf85063a_datetime_t date)
{
    if (!dev ) return ESP_ERR_INVALID_ARG;
	uint8_t buf[5] = {PCF85063A_RTC_DAY_ADDR,
					  decToBcd(date.day),
					  decToBcd(date.dotw),
					  decToBcd(date.month),
					  decToBcd(date.year - YEAR_OFFSET)};
	return pcf85063a_write_register(dev, buf, 5);
}

esp_err_t pcf85063a_set_time_date(pcf85063a_dev_t *dev, pcf85063a_datetime_t time)
{
    if (!dev ) return ESP_ERR_INVALID_ARG;
	uint8_t buf[8] = {PCF85063A_RTC_SECOND_ADDR,
					  decToBcd(time.sec),
					  decToBcd(time.min),
					  decToBcd(time.hour),
					  decToBcd(time.day),
					  decToBcd(time.dotw),
					  decToBcd(time.month),
					  decToBcd(time.year - YEAR_OFFSET)};
	return pcf85063a_write_register(dev, buf, 8);
}

esp_err_t pcf85063a_get_time_date(pcf85063a_dev_t *dev, pcf85063a_datetime_t *time)
{
    if (!dev ) return ESP_ERR_INVALID_ARG;
    esp_err_t ret;
    uint8_t bufss[7] = {0};

    ret = pcf85063a_read_register(dev, PCF85063A_RTC_SECOND_ADDR, bufss, 7);
	time->sec = bcdToDec(bufss[0] & 0x7F);
	time->min = bcdToDec(bufss[1] & 0x7F);
	time->hour = bcdToDec(bufss[2] & 0x3F);
	time->day = bcdToDec(bufss[3] & 0x3F);
	time->dotw = bcdToDec(bufss[4] & 0x07);
	time->month = bcdToDec(bufss[5] & 0x1F);
	time->year = bcdToDec(bufss[6]) + YEAR_OFFSET;

	return ret;
}

esp_err_t pcf85063a_set_offset(pcf85063a_dev_t *dev, int8_t offset, pcf85063a_offset_mode_t mode)
{
    if (!dev ||
        (mode != PCF85063A_OFFSET_MODE_TWO_HOURS &&
         mode != PCF85063A_OFFSET_MODE_FOUR_MINUTES) ||
        offset < PCF85063A_RTC_OFFSET_MIN ||
        offset > PCF85063A_RTC_OFFSET_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t value = (uint8_t)offset & PCF85063A_RTC_OFFSET_VALUE_MASK;
    if (mode == PCF85063A_OFFSET_MODE_FOUR_MINUTES) {
        value |= PCF85063A_RTC_OFFSET_MODE;
    }

    uint8_t buf[2] = {PCF85063A_RTC_OFFSET_ADDR, value};
    return pcf85063a_write_register(dev, buf, 2);
}

esp_err_t pcf85063a_get_offset(pcf85063a_dev_t *dev, int8_t *offset, pcf85063a_offset_mode_t *mode)
{
    if (!dev || !offset || !mode) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t raw;
    esp_err_t ret = pcf85063a_read_register(dev, PCF85063A_RTC_OFFSET_ADDR, &raw, 1);
    if (ret != ESP_OK) {
        return ret;
    }

    uint8_t raw_offset = raw & PCF85063A_RTC_OFFSET_VALUE_MASK;
    int8_t decoded_offset = (raw_offset & 0x40U) != 0
                                ? (int8_t)((int16_t)raw_offset - 0x80)
                                : (int8_t)raw_offset;
    pcf85063a_offset_mode_t decoded_mode = (raw & PCF85063A_RTC_OFFSET_MODE) != 0
                                               ? PCF85063A_OFFSET_MODE_FOUR_MINUTES
                                               : PCF85063A_OFFSET_MODE_TWO_HOURS;

    *offset = decoded_offset;
    *mode = decoded_mode;
    return ESP_OK;
}

esp_err_t pcf85063a_set_load_capacitance(pcf85063a_dev_t *dev, pcf85063a_load_capacitance_t capacitance)
{
    if (!dev ||
        (capacitance != PCF85063A_LOAD_CAPACITANCE_7_PF &&
         capacitance != PCF85063A_LOAD_CAPACITANCE_12_5_PF)) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t ctrl1;
    esp_err_t ret = pcf85063a_read_register(dev, PCF85063A_RTC_CTRL_1_ADDR, &ctrl1, 1);
    if (ret != ESP_OK) {
        return ret;
    }

    ctrl1 &= (uint8_t)~PCF85063A_RTC_CTRL_1_CAP_SEL;
    if (capacitance == PCF85063A_LOAD_CAPACITANCE_12_5_PF) {
        ctrl1 |= PCF85063A_RTC_CTRL_1_CAP_SEL;
    }

    uint8_t buf[2] = {PCF85063A_RTC_CTRL_1_ADDR, ctrl1};
    return pcf85063a_write_register(dev, buf, 2);
}

esp_err_t pcf85063a_get_load_capacitance(pcf85063a_dev_t *dev, pcf85063a_load_capacitance_t *capacitance)
{
    if (!dev || !capacitance) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t ctrl1;
    esp_err_t ret = pcf85063a_read_register(dev, PCF85063A_RTC_CTRL_1_ADDR, &ctrl1, 1);
    if (ret != ESP_OK) {
        return ret;
    }

    *capacitance = (ctrl1 & PCF85063A_RTC_CTRL_1_CAP_SEL) != 0
                       ? PCF85063A_LOAD_CAPACITANCE_12_5_PF
                       : PCF85063A_LOAD_CAPACITANCE_7_PF;
    return ESP_OK;
}

esp_err_t pcf85063a_enable_alarm(pcf85063a_dev_t *dev)
{
    if (!dev ) return ESP_ERR_INVALID_ARG;

    // Read current Control_2 register value to preserve MI, HMI, TF and COF
    uint8_t ctrl2_val;
    esp_err_t ret = pcf85063a_read_register(dev, PCF85063A_RTC_CTRL_2_ADDR, &ctrl2_val, 1);
    if (ret != ESP_OK) return ret;

    // Enable the alarm interrupt and clear the alarm flag
    ctrl2_val |= PCF85063A_RTC_CTRL_2_AIE;
    ctrl2_val &= ~PCF85063A_RTC_CTRL_2_AF;

    uint8_t buf[2] = {PCF85063A_RTC_CTRL_2_ADDR, ctrl2_val};
    return pcf85063a_write_register(dev, buf, 2);
}

esp_err_t pcf85063a_get_alarm_flag(pcf85063a_dev_t *dev, uint8_t *Value)
{
    if (!dev ) return ESP_ERR_INVALID_ARG;
    esp_err_t ret;

    ret = pcf85063a_read_register(dev, PCF85063A_RTC_CTRL_2_ADDR, Value, 1);
    *Value &= PCF85063A_RTC_CTRL_2_AF | PCF85063A_RTC_CTRL_2_AIE;

	return ret;
}

esp_err_t pcf85063a_set_alarm(pcf85063a_dev_t *dev, pcf85063a_datetime_t time)
{
    if (!dev ) return ESP_ERR_INVALID_ARG;
    
    uint8_t buf[6] = {PCF85063A_RTC_SECOND_ALARM,
		decToBcd(time.sec) & (~PCF85063A_RTC_ALARM),
		decToBcd(time.min) & (~PCF85063A_RTC_ALARM),
		decToBcd(time.hour) & (~PCF85063A_RTC_ALARM),
		PCF85063A_RTC_ALARM,      // Disable day 
		PCF85063A_RTC_ALARM};     // Disable weekday          
    return pcf85063a_write_register(dev, buf, 6);
}

esp_err_t pcf85063a_get_alarm(pcf85063a_dev_t *dev, pcf85063a_datetime_t *time)
{
    if (!dev ) return ESP_ERR_INVALID_ARG;
    esp_err_t ret;
    uint8_t bufss[5] = {0};

    ret = pcf85063a_read_register(dev, PCF85063A_RTC_SECOND_ALARM, bufss, 5);
    // Convert the BCD format seconds, minutes, hours, day, and weekday into decimal and store them in the time structure
	time->sec = bcdToDec(bufss[0] & 0x7F);	// Seconds, up to 7 valid bits, mask processing 										
	time->min = bcdToDec(bufss[1] & 0x7F);	// Minutes, up to 7 valid bits, mask processing 										 
	time->hour = bcdToDec(bufss[2] & 0x3F); // Hours, 24-hour format, up to 6 valid bits, mask processing 										 
	time->day = bcdToDec(bufss[3] & 0x3F);	// Date, up to 6 valid bits, mask processing 										
	time->dotw = bcdToDec(bufss[4] & 0x07); // Day of the week, up to 3 valid bits, mask processing 									

	return ret;
}

esp_err_t pcf85063a_enable_timer(pcf85063a_dev_t *dev, uint8_t timer_value, uint8_t timer_mode)
{
    if (!dev) return ESP_ERR_INVALID_ARG;
    
    // Timer value 0 stops the timer according to datasheet
    if (timer_value == 0) {
        return pcf85063a_disable_timer(dev);
    }
    
    // Use safe configuration sequence
    return pcf85063a_set_timer_safe(dev, timer_value, timer_mode);
}

esp_err_t pcf85063a_set_timer_value(pcf85063a_dev_t *dev, uint8_t timer_value)
{
    if (!dev) return ESP_ERR_INVALID_ARG;
    
    uint8_t buf[2] = {PCF85063A_RTC_TIMER_VAL, timer_value};
    return pcf85063a_write_register(dev, buf, 2);
}

esp_err_t pcf85063a_set_timer_mode(pcf85063a_dev_t *dev, uint8_t timer_mode)
{
    if (!dev) return ESP_ERR_INVALID_ARG;
    
    uint8_t buf[2] = {PCF85063A_RTC_TIMER_MODE, timer_mode};
    return pcf85063a_write_register(dev, buf, 2);
}

esp_err_t pcf85063a_get_timer_flag(pcf85063a_dev_t *dev, uint8_t *flag)
{
    if (!dev || !flag) return ESP_ERR_INVALID_ARG;
    esp_err_t ret;
    
    ret = pcf85063a_read_register(dev, PCF85063A_RTC_CTRL_2_ADDR, flag, 1);
    *flag &= PCF85063A_RTC_CTRL_2_TF;  // Mask to get only the timer flag bit
    
    return ret;
}

esp_err_t pcf85063a_clear_timer_flag(pcf85063a_dev_t *dev)
{
    if (!dev) return ESP_ERR_INVALID_ARG;
    esp_err_t ret;
    uint8_t ctrl2_val;
    
    // Read current Control_2 register value
    ret = pcf85063a_read_register(dev, PCF85063A_RTC_CTRL_2_ADDR, &ctrl2_val, 1);
    if (ret != ESP_OK) return ret;
    
    // Clear timer flag bit (write 0 to clear, preserve other bits)
    ctrl2_val &= ~PCF85063A_RTC_CTRL_2_TF;
    
    uint8_t buf[2] = {PCF85063A_RTC_CTRL_2_ADDR, ctrl2_val};
    return pcf85063a_write_register(dev, buf, 2);
}

esp_err_t pcf85063a_disable_timer(pcf85063a_dev_t *dev)
{
    if (!dev) return ESP_ERR_INVALID_ARG;
    esp_err_t ret;
    uint8_t timer_mode;
    
    // Read current timer mode
    ret = pcf85063a_read_register(dev, PCF85063A_RTC_TIMER_MODE, &timer_mode, 1);
    if (ret != ESP_OK) return ret;
    
    // Disable timer by clearing TE bit
    timer_mode &= ~PCF85063A_RTC_TIMER_MODE_TE;
    
    uint8_t buf[2] = {PCF85063A_RTC_TIMER_MODE, timer_mode};
    return pcf85063a_write_register(dev, buf, 2);
}

esp_err_t pcf85063a_get_timer_value(pcf85063a_dev_t *dev, uint8_t *timer_value)
{
    if (!dev || !timer_value) return ESP_ERR_INVALID_ARG;
    esp_err_t ret;
    uint8_t value1, value2;
    
    // Read timer value twice for consistency as recommended by datasheet
    ret = pcf85063a_read_register(dev, PCF85063A_RTC_TIMER_VAL, &value1, 1);
    if (ret != ESP_OK) return ret;
    
    ret = pcf85063a_read_register(dev, PCF85063A_RTC_TIMER_VAL, &value2, 1);
    if (ret != ESP_OK) return ret;
    
    // If values differ, timer is actively counting, use second reading
    *timer_value = value2;
    
    return ESP_OK;
}

esp_err_t pcf85063a_set_timer_safe(pcf85063a_dev_t *dev, uint8_t timer_value, uint8_t timer_mode)
{
    if (!dev) return ESP_ERR_INVALID_ARG;
    esp_err_t ret;
    
    // Disable timer first as recommended by datasheet
    ret = pcf85063a_disable_timer(dev);
    if (ret != ESP_OK) return ret;
    
    // Set timer value
    ret = pcf85063a_set_timer_value(dev, timer_value);
    if (ret != ESP_OK) return ret;
    
    // Set timer mode and enable
    ret = pcf85063a_set_timer_mode(dev, timer_mode | PCF85063A_RTC_TIMER_MODE_TE);
    
    return ret;
}

/**
 * Convert normal decimal numbers to binary coded decimal 
 **/
static uint8_t decToBcd(int val)
{
	return (uint8_t)((val / 10 * 16) + (val % 10));
}

/**
 * Convert binary coded decimal to normal decimal numbers  
 **/
static int bcdToDec(uint8_t val)
{
	return (int)((val / 16 * 10) + (val % 16));
}

/**
 * Convert time to string 
 **/
void pcf85063a_datetime_to_str(char *datetime_str, size_t size, pcf85063a_datetime_t time)
{
	snprintf(datetime_str, size, " %d.%d.%d  %d %d:%d:%d ", time.year, time.month,
			time.day, time.dotw, time.hour, time.min, time.sec);
}

esp_err_t pcf85063a_write_register(pcf85063a_dev_t *dev, uint8_t *pdata, uint8_t length) {
    if (!dev || !dev->dev_handle) return ESP_ERR_INVALID_ARG;
    
    return i2c_master_transmit(dev->dev_handle, pdata, length, 1000);
}

esp_err_t pcf85063a_read_register(pcf85063a_dev_t *dev, uint8_t reg, uint8_t *buffer, uint8_t length) {
    if (!dev || !buffer || length == 0 || !dev->dev_handle) return ESP_ERR_INVALID_ARG;
    
    return i2c_master_transmit_receive(dev->dev_handle, &reg, 1, buffer, length, 1000);
}