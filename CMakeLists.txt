cmake_minimum_required(VERSION 3.13...3.28)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if (NOT PICO_BOARD AND NOT DEFINED ENV{PICO_BOARD})
    set(PICO_BOARD waveshare_rp2040_zero)
endif ()

include(pico_sdk_import.cmake)
project(pico_serprog C CXX ASM)

pico_sdk_init()

add_executable(pico_serprog)
pico_generate_pio_header(pico_serprog ${CMAKE_CURRENT_LIST_DIR}/ws2812.pio)
target_sources(pico_serprog PRIVATE main.c usb_descriptors.c)
set_source_files_properties(main.c usb_descriptors.c PROPERTIES
    COMPILE_OPTIONS "-Wall;-Wextra;-Werror"
)
target_link_libraries(pico_serprog PRIVATE
    pico_stdlib
    pico_unique_id
    hardware_clocks
    hardware_pio
    hardware_spi
    hardware_watchdog
    tinyusb_device
)
pico_add_extra_outputs(pico_serprog)
