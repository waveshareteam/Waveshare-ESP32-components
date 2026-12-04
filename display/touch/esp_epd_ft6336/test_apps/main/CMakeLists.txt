idf_component_register(
    SRCS "test_esp_epd_ft6336.c"
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c freertos log
)
