cmake_minimum_required(VERSION 3.20)

project(Robot VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 实车程序共用的数据结构模块：传感器缓存、栅格、避障决策和地标字典。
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

# 课程单项算法以头文件提供，包括双栈、串解析、最短路径和快速排序。
add_library(AlgorithmPractice INTERFACE)
target_include_directories(AlgorithmPractice
    INTERFACE "${PROJECT_SOURCE_DIR}/Include"
)
target_sources(AlgorithmPractice
    INTERFACE "${PROJECT_SOURCE_DIR}/Include/algorithm_practice.h"
)

# 主程序连接 ROS 客户端和地图窗口，ROS 依赖由 cpp 子项目配置。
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
