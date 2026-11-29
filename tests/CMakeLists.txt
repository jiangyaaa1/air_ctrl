cmake_minimum_required(VERSION 3.16)
project(nav_host_tests C)
enable_testing()
set(CMAKE_C_STANDARD 11)
add_executable(test_navigation test_navigation.c ../Core/Src/nav_fusion.c
  ../Core/Src/nav_log.c
  ../Core/Src/flight_app.c ../Core/Src/vision_uart_rx.c ../Core/Src/mavlink_min.c
  ../Core/Src/vision_approach.c
    ../Core/Src/vision_servo.c
  ../Core/Src/mavlink_log.c)
target_include_directories(test_navigation PRIVATE ../Core/Inc)
target_compile_options(test_navigation PRIVATE -include ${CMAKE_CURRENT_SOURCE_DIR}/hal_stub.h
  -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_navigation PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_navigation PRIVATE m)
add_test(NAME navigation COMMAND test_navigation)

# LeakSanitizer cannot inspect processes in this sandbox; retain ASan/UBSan.
set_tests_properties(navigation PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_mavlink_parser test_mavlink_parser.c ../Core/Src/mavlink_min.c
  ../Core/Src/mavlink_log.c)
target_include_directories(test_mavlink_parser PRIVATE ../Core/Inc)
target_compile_options(test_mavlink_parser PRIVATE
  -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_mavlink_parser PRIVATE -fsanitize=address,undefined)
add_test(NAME mavlink_parser COMMAND test_mavlink_parser)
set_tests_properties(mavlink_parser PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_vision_servo test_vision_servo.c ../Core/Src/vision_servo.c)
target_include_directories(test_vision_servo PRIVATE ../Core/Inc)
target_compile_options(test_vision_servo PRIVATE
  -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_vision_servo PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_vision_servo PRIVATE m)
add_test(NAME vision_servo COMMAND test_vision_servo)
set_tests_properties(vision_servo PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")

add_executable(test_vision_approach test_vision_approach.c ../Core/Src/vision_approach.c)
target_include_directories(test_vision_approach PRIVATE ../Core/Inc)
target_compile_options(test_vision_approach PRIVATE -Wall -Wextra -Werror
  -fsanitize=address,undefined -fno-omit-frame-pointer -g)
target_link_options(test_vision_approach PRIVATE -fsanitize=address,undefined)
target_link_libraries(test_vision_approach PRIVATE m)
add_test(NAME vision_approach COMMAND test_vision_approach)
set_tests_properties(vision_approach PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
