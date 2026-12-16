# ESP-IDF project for env:fleet_tracker_idf only (Arduino-ESP32 2.0.17 as an ESP-IDF 4.4.7
# component, configuration in sdkconfig.defaults). env:fleet_tracker (Arduino's prebuilt
# libraries) ignores this file.
cmake_minimum_required(VERSION 3.16.0)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Arduino's own core is compiled here too: it needs the same board defines as our code
# (Serial = USB Serial/JTAG console, PSRAM board, log level) - see platformio.ini.
idf_build_set_property(COMPILE_OPTIONS "-DARDUINO_USB_MODE=1" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-DARDUINO_USB_CDC_ON_BOOT=1" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-DBOARD_HAS_PSRAM" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-DCORE_DEBUG_LEVEL=1" APPEND)
project(servotrix_tracker)
