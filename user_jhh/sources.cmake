# User-maintained module list. Paths are rooted at this file for both builds.
set(AIR_CTRL_USER_ROOT "${CMAKE_CURRENT_LIST_DIR}")
set(AIR_CTRL_FLIGHT_SOURCES
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight/flight_app.c
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight/flight_config.c
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight/flight_route.c
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight/flight_vision.c
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight/flight_rx.c
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight/flight_commands.c
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight/flight_safety.c
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight/flight_status.c
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight/flight_height.c
    ${AIR_CTRL_USER_ROOT}/core/Alg/Navigation/ground_height.c
    ${AIR_CTRL_USER_ROOT}/core/Alg/Navigation/takeoff_profile.c
)
set(AIR_CTRL_USER_INCLUDE_DIRS
    ${AIR_CTRL_USER_ROOT}/core/System
    ${AIR_CTRL_USER_ROOT}/core/APP/Config
    ${AIR_CTRL_USER_ROOT}/core/APP/Flight
    ${AIR_CTRL_USER_ROOT}/core/APP/Logger
    ${AIR_CTRL_USER_ROOT}/core/Alg/Navigation
    ${AIR_CTRL_USER_ROOT}/core/Alg/Vision
    ${AIR_CTRL_USER_ROOT}/core/BSP/Camera
    ${AIR_CTRL_USER_ROOT}/core/BSP/MAVLink
    ${AIR_CTRL_USER_ROOT}/core/HAL/UART
    ${AIR_CTRL_USER_ROOT}/core/HAL/Flash
    ${AIR_CTRL_USER_ROOT}/core/HAL/SD
    ${AIR_CTRL_USER_ROOT}/../ThirdParty/mavlink
)

set(AIR_CTRL_HEIGHT_SOURCE ${AIR_CTRL_USER_ROOT}/core/Alg/Vision/vision_height.c)
