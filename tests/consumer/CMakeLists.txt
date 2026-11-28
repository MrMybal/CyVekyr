# Minimal downstream project: proves `find_package(CyVekyr CONFIG REQUIRED)` from an install tree.
cmake_minimum_required(VERSION 3.24)
project(CyVekyrConsumer LANGUAGES CXX)
find_package(CyVekyr CONFIG REQUIRED)
add_executable(cyvekyr_consumer main.cpp)
target_link_libraries(cyvekyr_consumer PRIVATE CyVekyr::CyVekyr)
