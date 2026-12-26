cmake_minimum_required(VERSION 3.20)
project(BriansWirelessSurroundSound VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(brians_wireless_surround_dsp INTERFACE)
target_include_directories(brians_wireless_surround_dsp INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/dsp)

add_executable(brians_wireless_surround src/main.cpp)
target_link_libraries(brians_wireless_surround PRIVATE brians_wireless_surround_dsp)
