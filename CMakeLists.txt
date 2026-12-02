# 指定 CMake 最低版本（必须放在文件第一行）
cmake_minimum_required(VERSION 3.10)

# 定义项目名称和版本号
project(Robot VERSION 1.0)

# 设置 C++ 标准为 C++11，并要求编译器强制使用
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 添加全局头文件搜索路径
include_directories(${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/test)


# 创建可执行文件目标 MyExecutable（源文件为 src/main.cpp）
add_executable(MyExecutable main.cpp)


target_sources(MyExecutable PRIVATE
    src/Sensor.cpp
    test/test.cpp
    src/Map_model.cpp
    src/Decision.cpp
    src/DataLocation.cpp
    src/2，4，6，8合.cpp
)


# 将 MyLib 库链接到 MyExecutable 可执行文件
# target_link_libraries(MyExecutable MyLib)