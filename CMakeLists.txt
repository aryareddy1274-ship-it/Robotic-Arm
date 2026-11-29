
cmake_minimum_required(VERSION 3.20)

project(RoboticArmBuilder LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(RoboticArmBuilder
    src/main.cpp
    src/Robot.cpp
)

target_include_directories(RoboticArmBuilder PRIVATE
    "${CMAKE_SOURCE_DIR}/include"
    "${CMAKE_SOURCE_DIR}/external/eigen"
    "C:/raylib/w64devkit/include"
)

target_link_directories(RoboticArmBuilder PRIVATE
    "C:/raylib/w64devkit/lib"
)

target_link_libraries(RoboticArmBuilder PRIVATE
    raylib
    opengl32
    gdi32
    winmm
)
