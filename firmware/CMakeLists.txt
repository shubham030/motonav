# MotoNav — ESP32-C3 (XIAO) motorbike/bicycle telemetry tracker.
# IMU + GPS + baro -> BLE telemetry + offline CSV ride logs on SD. No display.
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(motonav)
