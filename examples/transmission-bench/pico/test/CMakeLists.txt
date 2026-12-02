# Host tests for the firmware's HX711 logic; no Pico SDK needed.
#   cmake -S test -B build-host && cmake --build build-host && ctest --test-dir build-host
cmake_minimum_required(VERSION 3.13)
project(load_cell_host_tests CXX)
set(CMAKE_CXX_STANDARD 17)

add_executable(hx711_test HX711Test.cpp)
target_include_directories(hx711_test PRIVATE ../include)
target_compile_options(hx711_test PRIVATE -Wall -Wextra -Werror)

enable_testing()
add_test(NAME hx711_test COMMAND hx711_test)
