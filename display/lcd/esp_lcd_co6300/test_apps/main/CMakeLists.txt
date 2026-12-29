idf_component_register(SRCS "main.c" REQUIRES esp_lcd_co6300 esp_driver_spi)

if(CONFIG_IDF_TARGET_ESP32P4)
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_lcd_new_panel_dpi")
endif()
