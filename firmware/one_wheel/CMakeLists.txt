# Explorer 6 one-wheel bench test on a Raspberry Pi Pico (plain pico-sdk, BSD-3; USB console on TinyUSB, MIT).
cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico)
set(PICO_NO_PICOTOOL 1)                  # no host tools: the UF2 is made by tools/build_drive_board.py
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(one_wheel C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(one_wheel main.cpp)
target_include_directories(one_wheel PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../lib/rover_core/src)
target_compile_options(one_wheel PRIVATE -Wall -Wno-unused-function)
# a laptop that stops reading may hold the 10 ms scan up for 2 ms at most, not the SDK's 500 ms
target_compile_definitions(one_wheel PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000)
target_link_libraries(one_wheel pico_stdlib hardware_pio hardware_pwm hardware_adc hardware_watchdog)
pico_enable_stdio_uart(one_wheel 0)
pico_enable_stdio_usb(one_wheel 1)
