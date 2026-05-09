cmake_minimum_required(VERSION 3.16)

project(MarsRoverNavigation LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(mars_rover
    src/CommandQueue.cpp
    src/ConsoleRenderer.cpp
    src/HtmlRenderer.cpp
    src/main.cpp
    src/MapManager.cpp
    src/Navigation.cpp
    src/Rover.cpp
    src/Sensors.cpp
    src/Telemetry.cpp
    src/Types.cpp
)

target_include_directories(mars_rover PRIVATE include)

if (MSVC)
    target_compile_options(mars_rover PRIVATE /W4)
else()
    target_compile_options(mars_rover PRIVATE -Wall -Wextra -pedantic)
endif()
