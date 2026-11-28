cmake_minimum_required(VERSION 3.22)
project(wheel-sim)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)

find_package(raylib QUIET)
if (NOT raylib_FOUND)
    FetchContent_Declare(
        raylib
        GIT_REPOSITORY https://github.com/raysan5/raylib.git
        GIT_TAG 6.2
        GIT_SHALLOW 1
    )
    FetchContent_MakeAvailable(raylib)
endif()

FetchContent_Declare(
    raylib-cpp
    GIT_REPOSITORY https://github.com/robloach/raylib-cpp
    GIT_TAG v6.0.3
)

FetchContent_MakeAvailable(raylib-cpp)

add_executable(one_wheel one_wheel.cpp)
add_executable(car car.cpp)

target_link_libraries(one_wheel PRIVATE raylib raylib_cpp)
target_link_libraries(car PRIVATE raylib raylib_cpp)
