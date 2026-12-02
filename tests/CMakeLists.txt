cmake_minimum_required(VERSION 3.16)
project(nav_host_tests C)
enable_testing()
set(CMAKE_C_STANDARD 11)
include(${CMAKE_CURRENT_LIST_DIR}/../user_jhh/sources.cmake)
add_executable(test_navigation
    test_navigation.c
    ${AIR_CTRL_FLIGHT_SOURCES}
    ${AIR_CTRL_HEIGHT_SOURCE}
    ../user_jhh/core/Alg/Navigation/nav_fusion.c
    ../user_jhh/core/APP/Logger/nav_log.c
    ../user_jhh/core/BSP/Camera/vision_uart_rx.c
    ../user_jhh/core/BSP/MAVLink/mavlink_min.c
    ../user_jhh/core/Alg/Vision/vision_approach.c
    ../user_jhh/core/Alg/Vision/vision_servo.c
    ../user_jhh/core/APP/Logger/mavlink_log.c)
target_include_directories(test_navigation PRIVATE ../Core/Inc ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_options(test_navigation PRIVATE -include ${CMAKE_CURRENT_SOURCE_DIR}/hal_stub.h
  -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_navigation PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_navigation PRIVATE m)
add_test(NAME navigation COMMAND test_navigation)
add_test(NAME height_alignment COMMAND test_navigation --height-alignment)
add_test(NAME visual_range_offset COMMAND test_navigation --visual-range-offset)
add_test(NAME independent_visual_targets COMMAND test_navigation --independent-targets)

# LeakSanitizer cannot inspect processes in this sandbox; retain ASan/UBSan.
set_tests_properties(navigation PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
set_tests_properties(height_alignment PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
set_tests_properties(visual_range_offset PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
set_tests_properties(independent_visual_targets PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_mavlink_parser test_mavlink_parser.c ../user_jhh/core/BSP/MAVLink/mavlink_min.c
  ../user_jhh/core/APP/Logger/mavlink_log.c)
target_include_directories(test_mavlink_parser PRIVATE ../Core/Inc ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_options(test_mavlink_parser PRIVATE
  -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_mavlink_parser PRIVATE -fsanitize=address,undefined)
add_test(NAME mavlink_parser COMMAND test_mavlink_parser)
set_tests_properties(mavlink_parser PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_vision_servo test_vision_servo.c ../user_jhh/core/Alg/Vision/vision_servo.c)
target_include_directories(test_vision_servo PRIVATE ../Core/Inc ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_options(test_vision_servo PRIVATE
  -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_vision_servo PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_vision_servo PRIVATE m)
add_test(NAME vision_servo COMMAND test_vision_servo)
set_tests_properties(vision_servo PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_vision_approach test_vision_approach.c ${AIR_CTRL_HEIGHT_SOURCE} ../user_jhh/core/Alg/Vision/vision_approach.c)
target_include_directories(test_vision_approach PRIVATE ../Core/Inc ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_options(test_vision_approach PRIVATE -Wall -Wextra -Werror
  -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_vision_approach PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_vision_approach PRIVATE m)
add_test(NAME vision_approach COMMAND test_vision_approach)
set_tests_properties(vision_approach PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_executable(flight_config_layout flight_config_layout.c)
target_include_directories(flight_config_layout PRIVATE ../Core/Inc ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_options(flight_config_layout PRIVATE -Wall -Wextra -Werror)
target_link_libraries(flight_config_layout PRIVATE m)
add_test(NAME flight_config COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/test_flight_config.py $<TARGET_FILE:flight_config_layout>)
add_test(NAME sd_poweron COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/test_sd_poweron.py)

add_executable(test_ground_height test_ground_height.c
  ../user_jhh/core/Alg/Navigation/ground_height.c)
target_include_directories(test_ground_height PRIVATE ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_options(test_ground_height PRIVATE -Wall -Wextra -Werror
  -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_ground_height PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_ground_height PRIVATE m)
add_test(NAME ground_height COMMAND test_ground_height)
set_tests_properties(ground_height PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_ground_mount test_ground_mount.c
  ../user_jhh/core/Alg/Navigation/ground_height.c)
target_include_directories(test_ground_mount PRIVATE ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_definitions(test_ground_mount PRIVATE
  RANGE_SENSOR_X_M=0.03f RANGE_SENSOR_Y_M=-0.02f RANGE_SENSOR_Z_M=0.05f)
target_compile_options(test_ground_mount PRIVATE -Wall -Wextra -Werror
  -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_ground_mount PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_ground_mount PRIVATE m)
add_test(NAME ground_mount COMMAND test_ground_mount)
set_tests_properties(ground_mount PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_height_tracking test_height_tracking.c ${AIR_CTRL_HEIGHT_SOURCE}
  ../user_jhh/core/Alg/Vision/vision_approach.c
  ../user_jhh/core/Alg/Navigation/ground_height.c)
target_include_directories(test_height_tracking PRIVATE ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_options(test_height_tracking PRIVATE -Wall -Wextra -Werror
  -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_height_tracking PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_height_tracking PRIVATE m)
add_test(NAME height_tracking COMMAND test_height_tracking)
set_tests_properties(height_tracking PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_takeoff_profile test_takeoff_profile.c
  ../user_jhh/core/Alg/Navigation/takeoff_profile.c
  ../user_jhh/core/Alg/Navigation/ground_height.c)
target_include_directories(test_takeoff_profile PRIVATE ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_options(test_takeoff_profile PRIVATE -Wall -Wextra -Werror
  -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_takeoff_profile PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_takeoff_profile PRIVATE m)
add_test(NAME takeoff_profile COMMAND test_takeoff_profile)
set_tests_properties(takeoff_profile PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_vision_height_guards test_vision_height_guards.c
  ${AIR_CTRL_HEIGHT_SOURCE} ../user_jhh/core/Alg/Navigation/nav_fusion.c)
target_include_directories(test_vision_height_guards PRIVATE ${AIR_CTRL_USER_INCLUDE_DIRS})
target_compile_options(test_vision_height_guards PRIVATE -Wall -Wextra -Werror
  -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_vision_height_guards PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_vision_height_guards PRIVATE m)
add_test(NAME vision_height_guards COMMAND test_vision_height_guards)
set_tests_properties(vision_height_guards PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
add_test(NAME height_guard_integration COMMAND test_navigation --height-guards)
set_tests_properties(height_guard_integration PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
