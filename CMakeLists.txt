cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME air_ctrl)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_custom_target(flight_build_stamp
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/web/build_id.py
            ${CMAKE_BINARY_DIR}/generated/flight_build_id.h
    BYPRODUCTS ${CMAKE_BINARY_DIR}/generated/flight_build_id.h
    VERBATIM
)
add_dependencies(${CMAKE_PROJECT_NAME} flight_build_stamp)
target_include_directories(${CMAKE_PROJECT_NAME} BEFORE PRIVATE
    ${CMAKE_BINARY_DIR}/generated
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Bound the HAL SD card-ready wait so the logger can answer SWD requests.
target_compile_definitions(STM32_Drivers PRIVATE SDMMC_SWDATATIMEOUT=2000U)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/flight_app.c
    Core/Src/nav_fusion.c
    Core/Src/nav_log.c
    Core/Src/mavlink_min.c
    Core/Src/mavlink_log.c
    Core/Src/mavlink_flash.c
    Core/Src/mavlink_flash_hal.c
    Core/Src/vision_uart_rx.c
    Core/Src/vision_approach.c
    Core/Src/vision_servo.c
    Core/Src/board_log.c
    Core/Src/sd_disk.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rtc.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rtc_ex.c
    ThirdParty/FatFs/ff.c
    ThirdParty/FatFs/option/ccsbcs.c
    ThirdParty/FreeRTOS/tasks.c
    ThirdParty/FreeRTOS/list.c
    ThirdParty/FreeRTOS/port/port.c
)

# Generate images for standalone flash tools as well.
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.bin
    VERBATIM
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ThirdParty/FatFs
    ThirdParty/FreeRTOS/include
    ThirdParty/FreeRTOS/port
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
