cmake_minimum_required(VERSION 3.16)
project(planner_engine_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(test_planner
    test_planner.cpp
)

target_link_libraries(test_planner
    PRIVATE
        planner_engine
        GTest::gtest_main
        GTest::gmock
)

include(GoogleTest)
gtest_discover_tests(test_planner)
