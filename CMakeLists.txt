cmake_minimum_required(VERSION 3.20)
project(i2c_checker CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(i2c_checker src/main.cpp)
target_compile_options(i2c_checker PRIVATE -Wall -Wextra -pedantic)

add_custom_command(
   OUTPUT  ${CMAKE_CURRENT_BINARY_DIR}/libi2csim.so
   COMMAND ${CMAKE_COMMAND} -E copy
           ${CMAKE_CURRENT_SOURCE_DIR}/sim/libi2csim.so
           ${CMAKE_CURRENT_BINARY_DIR}/libi2csim.so
   DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/sim/libi2csim.so
)

add_custom_target(copy_data16 ALL
   DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/libi2csim.so
)

add_dependencies(i2c_checker copy_data16)