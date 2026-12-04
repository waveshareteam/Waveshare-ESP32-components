idf_component_register(
    SRCS "../../examples/basic/main/main.c"
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c freertos log
)
