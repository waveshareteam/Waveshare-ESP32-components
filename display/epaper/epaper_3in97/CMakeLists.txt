idf_component_register(SRCS "epaper_3in97.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_gpio esp_driver_spi
                       PRIV_REQUIRES esp_timer esp_rom freertos)
