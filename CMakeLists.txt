

cmake_minimum_required(VERSION 3.20.0)
set(BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

set(DTC_OVERLAY_FILE servo2350.overlay)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(servo2350)

add_subdirectory(drivers)

target_sources(app PRIVATE src/main.c)
