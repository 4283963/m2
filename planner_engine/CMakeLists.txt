cmake_minimum_required(VERSION 3.16)
project(planner_engine VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BUILD_TESTS "Build test executable" ON)

add_library(planner_engine
    src/grid_map.cpp
    src/astar.cpp
    src/dstar.cpp
    src/planner.cpp
    src/conflict_detector.cpp
    src/cbs_planner.cpp
)

target_include_directories(planner_engine
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_compile_options(planner_engine PRIVATE
    -Wall -Wextra -Wpedantic
    $<$<CONFIG:Release>:-O3>
    $<$<CONFIG:Debug>:-g -O0>
)

if(BUILD_TESTS)
    add_executable(planner_demo src/main.cpp)
    target_link_libraries(planner_demo PRIVATE planner_engine)

    enable_testing()
    add_subdirectory(tests)
endif()

install(TARGETS planner_engine
    EXPORT planner_engineTargets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)

install(DIRECTORY include/planner_engine
    DESTINATION include
    FILES_MATCHING PATTERN "*.h"
)
