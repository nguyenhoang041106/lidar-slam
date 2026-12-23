cmake_minimum_required(VERSION 3.20)
project(lidar_slam CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(SLAM_SANITIZE "Build with the address and undefined behaviour sanitizers" OFF)

add_compile_options(-Wall -Wextra -Wpedantic -Wshadow)
if(SLAM_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all)
  add_link_options(-fsanitize=address,undefined)
endif()

file(GLOB CORE_SOURCES CONFIGURE_DEPENDS src/core/*.cpp src/sim/*.cpp src/nav/*.cpp src/io/*.cpp)
add_library(slam_core STATIC ${CORE_SOURCES})
target_include_directories(slam_core PUBLIC src)

add_executable(slam apps/slam_cli.cpp)
target_link_libraries(slam PRIVATE slam_core)

enable_testing()
file(GLOB TEST_SOURCES CONFIGURE_DEPENDS tests/*.cpp)
add_executable(slam_tests ${TEST_SOURCES})
target_link_libraries(slam_tests PRIVATE slam_core)
foreach(part 1 2 3 4)
  add_test(NAME slam_tests_${part} COMMAND slam_tests ${part}/4)
endforeach()
