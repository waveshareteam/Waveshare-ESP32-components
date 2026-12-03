get_filename_component(panel_component_dir "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
get_filename_component(panel_component_name "${panel_component_dir}" NAME)
idf_component_register(SRCS "main.c" PRIV_REQUIRES "${panel_component_name}" esp_driver_spi)
