cmake_minimum_required(VERSION 3.20)
project(haptic_guard LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(haptic_guard INTERFACE)
target_include_directories(haptic_guard INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(MSVC)
    target_compile_options(haptic_guard INTERFACE /W4 /O2)
else()
    target_compile_options(haptic_guard INTERFACE -O3 -Wall -Wextra -Werror)
endif()

add_executable(haptic_guard_sim src/sim_main.cpp)
target_link_libraries(haptic_guard_sim PRIVATE haptic_guard)

enable_testing()
add_executable(haptic_guard_tests tests/test_haptic_guard.cpp)
target_link_libraries(haptic_guard_tests PRIVATE haptic_guard)
add_test(NAME haptic_guard_tests COMMAND haptic_guard_tests)
add_test(NAME haptic_guard_force_limit COMMAND haptic_guard_sim)
