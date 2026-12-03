cmake_minimum_required(VERSION 3.20)

project(rosmaster
    DESCRIPTION "A simple C++ client of DSA small car project"
    LANGUAGES CXX
    VERSION 0.1.0
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---------------------------------------------------------------- 选项
option(BUILD_TEST    "build test programs"              OFF)
option(BUILD_EXAMPLE "build example programs"           OFF)
option(BUILD_VIEW    "build the ImGui grid-map window"  ON)

# ---------------------------------------------------------------- 依赖
# TODO: 现在只有 FetchContent 一条路；以后可以加"先找系统里已装的，找不到再下载"
include(FetchContent)

# IXWebSocket：客户端 + 测试用的服务端（MockRosbridge）
set(USE_TLS             FALSE   CACHE BOOL "" FORCE)
set(USE_ZLIB            FALSE   CACHE BOOL "" FORCE)
set(USE_ASYNC_DNS       TRUE    CACHE BOOL "" FORCE)
set(IXWEBSOCKET_INSTALL FALSE   CACHE BOOL "" FORCE)

FetchContent_Declare(ixwebsocket
    GIT_REPOSITORY "https://github.com/machinezone/IXWebSocket.git"
    GIT_TAG v13.0.0
    GIT_SHALLOW TRUE
)

# nlohmann_json
set(JSON_BuildTests  OFF CACHE BOOL "" FORCE)
set(JSON_Install     OFF CACHE BOOL "" FORCE)

FetchContent_Declare(nlohmann_json
    GIT_REPOSITORY "https://github.com/nlohmann/json.git"
    GIT_TAG v3.12.0
    GIT_SHALLOW TRUE
)

FetchContent_MakeAvailable(ixwebsocket nlohmann_json)

find_package(Threads REQUIRED)

# ---------------------------------------------------------------- 核心库
add_library(rosmaster
    source/src/basicType.cpp
    source/src/car.cpp
    source/src/carObject.cpp
    source/src/gridMap.cpp
    source/src/mapIo.cpp
    source/src/pendingCalls.cpp
    source/src/protocol.cpp
    source/src/wsClient.cpp
)
add_library(rosmaster::rosmaster ALIAS rosmaster)

target_include_directories(rosmaster
    PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/source/inc
)

target_link_libraries(rosmaster
    PRIVATE
        ixwebsocket::ixwebsocket
        nlohmann_json::nlohmann_json
        Threads::Threads
)

if (MSVC)
    target_compile_options(rosmaster PRIVATE /utf-8 /W4)
else()
    target_compile_options(rosmaster PRIVATE -Wall -Wextra)
endif()

# 头文件给 IDE 用
target_sources(rosmaster
    PUBLIC
        FILE_SET HEADERS
        BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
        FILES
            include/rosmaster/basicType.h
            include/rosmaster/car.h
            include/rosmaster/frameType.h
            include/rosmaster/gridMap.h
)

# ---------------------------------------------------------------- 显示模块
# 独立的静态库 rosmaster_view：核心库的依赖图里不会出现 GL / GLFW / ImGui。
# 注意：这几个依赖走 FetchContent，configure 阶段需要能访问 GitHub；
# 拉不到就是 configure 失败，想跳过显示模块请用 -DBUILD_VIEW=OFF。
if (BUILD_VIEW)
    set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL        OFF CACHE BOOL "" FORCE)

    FetchContent_Declare(glfw
        GIT_REPOSITORY "https://github.com/glfw/glfw.git"
        GIT_TAG 3.4
        GIT_SHALLOW TRUE
    )
    FetchContent_Declare(imgui
        GIT_REPOSITORY "https://github.com/ocornut/imgui.git"
        GIT_TAG v1.91.8
        GIT_SHALLOW TRUE
    )
    # glfw 带 CMakeLists；imgui 没有，MakeAvailable 只负责把源码拉下来
    FetchContent_MakeAvailable(glfw imgui)

    add_library(imgui STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
    )
    target_include_directories(imgui PUBLIC
        ${imgui_SOURCE_DIR}
        ${imgui_SOURCE_DIR}/backends
    )
    target_link_libraries(imgui PUBLIC glfw)

    add_library(rosmaster_view STATIC source/src/mapView.cpp)
    add_library(rosmaster::view ALIAS rosmaster_view)
    target_include_directories(rosmaster_view PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
    # 我们自己在 mapView.cpp 里调 GL 函数，所以要显式链 OpenGL（Windows 上是 opengl32）
    find_package(OpenGL REQUIRED)
    target_link_libraries(rosmaster_view
        PUBLIC rosmaster::rosmaster imgui OpenGL::GL
    )
    if (MSVC)
        target_compile_options(rosmaster_view PRIVATE /utf-8 /W4)
    else()
        target_compile_options(rosmaster_view PRIVATE -Wall -Wextra)
    endif()
else()
    message(STATUS "BUILD_VIEW=OFF：不编显示模块，核心库没有任何 GL / ImGui 依赖")
endif()

# ---------------------------------------------------------------- 测试与示例
if (BUILD_TEST)
    enable_testing()
    add_subdirectory(test)
endif()

if (BUILD_EXAMPLE)
    add_subdirectory(example)
endif()
