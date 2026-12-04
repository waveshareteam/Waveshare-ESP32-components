get_filename_component(panel_dir "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
set(local_component "")
if(EXISTS "${panel_dir}/include/epaper_1in54.h")
    get_filename_component(local_component "${panel_dir}" NAME)
endif()

idf_component_register(
    SRCS "main.c"
    PRIV_REQUIRES ${local_component} esp_driver_gpio esp_driver_spi esp_timer freertos
)
