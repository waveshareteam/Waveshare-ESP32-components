idf_component_register(
    SRCS "src/epaper_1in54g.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_driver_spi
    PRIV_REQUIRES esp_timer esp_rom heap freertos
)
