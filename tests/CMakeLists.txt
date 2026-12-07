cmake_minimum_required(VERSION 3.16)
project(automotive_voltmeter_host_tests C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(battery_model STATIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../components/battery_model/battery_model.c
)
target_include_directories(battery_model PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../components/battery_model/include
)
target_compile_options(battery_model PRIVATE -Wall -Wextra -Werror -Wpedantic)
target_link_libraries(battery_model PUBLIC m)

enable_testing()

add_executable(test_battery_model test_battery_model.c)
target_compile_options(test_battery_model PRIVATE -Wall -Wextra -Werror -Wpedantic)
target_link_libraries(test_battery_model PRIVATE battery_model)

add_test(NAME battery_model COMMAND test_battery_model)
