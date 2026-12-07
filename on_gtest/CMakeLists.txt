cmake_minimum_required(VERSION 3.16)
project(robocup_gtest_practice LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(GTest REQUIRED)
include(GoogleTest)
enable_testing()

add_library(ball_tracker STATIC src/ball_tracker.cpp)
target_include_directories(ball_tracker PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(ball_tracker PRIVATE -Wall -Wextra -Werror -pedantic)

add_executable(student_tests tests/student_tests.cpp)
target_link_libraries(student_tests PRIVATE ball_tracker GTest::gtest_main)
target_compile_options(student_tests PRIVATE -Wall -Wextra -Werror -pedantic)

gtest_discover_tests(student_tests)
