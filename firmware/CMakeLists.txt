cmake_minimum_required(VERSION 3.16)
set(ENV{ESPTOOL_WRAPPER} "${CMAKE_CURRENT_LIST_DIR}/esptool_guard.py")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(daikin_air_ble)
