idf_component_register(
    SRCS "test_epaper_1in54g.c"
    PRIV_REQUIRES esp_driver_gpio esp_driver_spi esp_timer freertos
)
