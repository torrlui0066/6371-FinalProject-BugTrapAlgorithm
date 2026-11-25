cmake_minimum_required(VERSION 3.10)
project(bugTrap)

set(CMAKE_CXX_STANDARD 14)

find_package(ARGOS3 REQUIRED)
include_directories(${ARGOS3_INCLUDE_DIRS})
link_directories(${ARGOS3_LIBRARY_DIRS})

add_subdirectory(controlllers/footbot_foraging)
add_subdirectory(loop_functions)
