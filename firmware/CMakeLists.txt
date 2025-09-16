cmake_minimum_required(VERSION 3.20)

# SDK Setup
set(PICO_SDK_FETCH_FROM_GIT ON)
set(PICO_BOARD "pico_w")
set(CYW43_LWIP 1)
include(cmake/pico_sdk_import.cmake)

# Language setup
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

project(pico-linefollower VERSION 0.1 LANGUAGES C CXX)

pico_sdk_init()

add_subdirectory(src)
