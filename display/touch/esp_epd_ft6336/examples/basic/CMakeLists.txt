cmake_minimum_required(VERSION 3.22)

# In a checkout or unpacked component, use the adjacent driver. A standalone
# Registry example resolves its driver using main/idf_component.yml.
get_filename_component(driver_dir "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
if(EXISTS "${driver_dir}/include/esp_epd_ft6336.h")
    set(ENV{IDF_COMPONENT_MANAGER} 0)
    set(EXTRA_COMPONENT_DIRS "${driver_dir}")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(esp_epd_ft6336_basic)
