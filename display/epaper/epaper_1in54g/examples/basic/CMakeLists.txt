cmake_minimum_required(VERSION 3.22)

# Use the local driver from a checkout or unpacked archive.
get_filename_component(panel_dir "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
if(EXISTS "${panel_dir}/include/epaper_1in54g.h")
    set(ENV{IDF_COMPONENT_MANAGER} 0)
    set(EXTRA_COMPONENT_DIRS "${panel_dir}")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(epaper_1in54g_basic)
