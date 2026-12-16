# Firmware sources for env:fleet_tracker_idf (ESP-IDF build). Same set as env:fleet_tracker's
# build_src_filter: everything under src/ except the bench test programs in src/test_fw/.
FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.c ${CMAKE_SOURCE_DIR}/src/*.cpp)
list(FILTER app_sources EXCLUDE REGEX "/src/test_fw/")
idf_component_register(SRCS ${app_sources} INCLUDE_DIRS "." "../include")
