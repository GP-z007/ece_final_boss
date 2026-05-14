# firmware/CMakeLists.txt
# Top-level CMake file for the USB-OTG Hazard Detection firmware.
# Targets ESP32-S3 with ESP-IDF v5.x.

cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(hazard_detector)
