cmake_minimum_required(VERSION 3.20)

project(Robot VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Core modules shared by the integrated application.
add_library(robot_core STATIC
    src/Sensor.cpp
    src/Map_model.cpp
    src/Decision.cpp
    src/DataLocation.cpp
)

target_include_directories(robot_core
    PUBLIC
        "${PROJECT_SOURCE_DIR}/Include"
    PRIVATE
        "${PROJECT_SOURCE_DIR}/test"
)

# Header-only algorithms extracted from the other team's practice file.
add_library(AlgorithmPractice INTERFACE)
target_include_directories(AlgorithmPractice
    INTERFACE "${PROJECT_SOURCE_DIR}/Include"
)
target_sources(AlgorithmPractice
    INTERFACE "${PROJECT_SOURCE_DIR}/Include/algorithm_practice.h"
)

# The main system-chain demo uses both the ROS client and its map window.
# Dependencies are fetched by cpp/CMakeLists.txt during configuration.
option(BUILD_ROSMASTER "Build the ROSMASTER C++ client and main demo" ON)
option(BUILD_ROSMASTER_VIEW "Build the ROS map window" ON)

if(BUILD_ROSMASTER)
    set(BUILD_VIEW "${BUILD_ROSMASTER_VIEW}" CACHE BOOL "Build the ROS map window" FORCE)
    add_subdirectory(cpp)

    add_executable(MyExecutable main.cpp)
    target_link_libraries(MyExecutable PRIVATE robot_core rosmaster::rosmaster)
    if(BUILD_ROSMASTER_VIEW)
        target_link_libraries(MyExecutable PRIVATE rosmaster::view)
    else()
        message(FATAL_ERROR "main.cpp uses MapView; configure with -DBUILD_ROSMASTER_VIEW=ON")
    endif()
endif()
