# Minimal downstream project: proves `find_package(CyVekyr 0.2 CONFIG REQUIRED)` from an install tree.
cmake_minimum_required(VERSION 3.24)
project(CyVekyrConsumer LANGUAGES CXX)
find_package(CyVekyr 0.2 CONFIG REQUIRED)
add_executable(cyvekyr_consumer main.cpp)
target_link_libraries(cyvekyr_consumer PRIVATE CyVekyr::CyVekyr)
get_target_property(consumer_cyskalyr_type CySkalyr::CySkalyr TYPE)
if(WIN32 AND consumer_cyskalyr_type STREQUAL "SHARED_LIBRARY")
    add_custom_command(TARGET cyvekyr_consumer POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_RUNTIME_DLLS:cyvekyr_consumer> $<TARGET_FILE_DIR:cyvekyr_consumer>
        COMMAND_EXPAND_LISTS)
endif()
