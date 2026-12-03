cmake_minimum_required(VERSION 3.22)

get_filename_component(panel_component_dir "../.." ABSOLUTE)
set(EXTRA_COMPONENT_DIRS "${panel_component_dir}")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(epaper_3in97_basic)
