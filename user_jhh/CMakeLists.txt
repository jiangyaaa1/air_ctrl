# Include the same source/include manifest used by the host test project.
include(${CMAKE_CURRENT_LIST_DIR}/sources.cmake)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${AIR_CTRL_FLIGHT_SOURCES}
    ${AIR_CTRL_HEIGHT_SOURCE}
    core/System/flight_task.c
    core/System/Callback.c
    core/Alg/Navigation/nav_fusion.c
    core/Alg/Vision/vision_approach.c
    core/Alg/Vision/vision_servo.c
    core/BSP/MAVLink/mavlink_min.c
    core/BSP/Camera/vision_uart_rx.c
    core/APP/Logger/nav_log.c
    core/APP/Logger/mavlink_log.c
    core/APP/Logger/mavlink_flash.c
    core/APP/Logger/board_log.c
    core/HAL/UART/px4_uart.c
    core/HAL/Flash/mavlink_flash_hal.c
    core/HAL/SD/sd_disk.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${AIR_CTRL_USER_INCLUDE_DIRS})
