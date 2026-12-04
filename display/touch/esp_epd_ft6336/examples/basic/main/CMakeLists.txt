get_filename_component(driver_dir "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
if(EXISTS "${driver_dir}/include/esp_epd_ft6336.h")
    get_filename_component(local_driver "${driver_dir}" NAME)
endif()

idf_component_register(
    SRCS "main.c"
    PRIV_REQUIRES ${local_driver} esp_driver_gpio esp_driver_i2c freertos log
)
