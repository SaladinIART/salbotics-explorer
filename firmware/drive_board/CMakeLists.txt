# Rover 2A drive board firmware (CP-R8) on the plain pico-sdk (BSD-3). See README.md for the build.
cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico)                     # bare RP2040 + W25Q16 flash + 12 MHz crystal: the Pico's boot stage 2 fits
set(PICO_NO_PICOTOOL 1)                  # no host tools: UF2 made by tools/bin2uf2.py
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(rover2_drive C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(rover2_drive main.cpp)
target_include_directories(rover2_drive PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/../lib/rover_core/src)
target_compile_options(rover2_drive PRIVATE -Wall -Wno-unused-function)
target_link_libraries(rover2_drive pico_stdlib hardware_pio hardware_pwm hardware_i2c hardware_uart hardware_irq hardware_adc
                      hardware_watchdog)
pico_enable_stdio_uart(rover2_drive 0)   # UART0 is the link, not a console
pico_enable_stdio_usb(rover2_drive 0)
