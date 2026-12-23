idf_component_register(
    SRCS "esp_lcd_st7123.c" "lcd_st7123_board_init.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_lcd esp_driver_i2c
    PRIV_REQUIRES esp_driver_gpio
)
