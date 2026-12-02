add_executable(test_basicType test_basicType.cpp)
target_link_libraries(test_basicType PRIVATE rosmaster::rosmaster)
add_test(NAME basicType COMMAND test_basicType)

# protocol / mapIo 是私有头，测试要单独拿到 source/inc
add_executable(test_protocol test_protocol.cpp)
target_link_libraries(test_protocol PRIVATE rosmaster::rosmaster nlohmann_json::nlohmann_json)
target_include_directories(test_protocol PRIVATE ${CMAKE_SOURCE_DIR}/source/inc)
add_test(NAME protocol COMMAND test_protocol)

add_executable(test_car_connect test_car_connect.cpp)
target_link_libraries(test_car_connect PRIVATE rosmaster::rosmaster)
add_test(NAME car_connect COMMAND test_car_connect)

# ---------------------------------------------------------------- 栅格地图
# 把仓库里的参考地图拷到 build/testdata，测试用相对路径访问（路径里没有中文）
set(_map_refs "${CMAKE_CURRENT_SOURCE_DIR}/../../python_client/拍图输出")
set(_maze_refs
    "${CMAKE_CURRENT_SOURCE_DIR}/../../python_client/rosmaster-client-0.3.0-src/rosmaster-client-0.3.0/tests/data/maps")
file(COPY "${_map_refs}/matched_map.yaml" "${_map_refs}/matched_map.pgm"
     "${_maze_refs}/maze_3_6x6.yaml" "${_maze_refs}/maze_3_6x6.pgm"
     DESTINATION "${CMAKE_BINARY_DIR}/testdata")
# test/map 里的真实案例（含对照图，PGM/YAML 一起拷，保持 image 字段能对上）
file(COPY "${CMAKE_CURRENT_SOURCE_DIR}/map/" DESTINATION "${CMAKE_BINARY_DIR}/testdata/maze")

add_executable(test_gridMap test_gridMap.cpp)
target_link_libraries(test_gridMap PRIVATE rosmaster::rosmaster)
target_compile_definitions(test_gridMap PRIVATE
    TEST_DATA_DIR="testdata"
    TEST_OUT_DIR="testdata/out")
add_test(NAME gridMap COMMAND test_gridMap)
# 用相对路径访问 testdata，所以工作目录钉在 build 根
set_tests_properties(gridMap PROPERTIES WORKING_DIRECTORY "${CMAKE_BINARY_DIR}")

# 跨语言对拍用的小工具（由 cross_check.py 驱动）
add_executable(map_tool map_tool.cpp)
target_link_libraries(map_tool PRIVATE rosmaster::rosmaster)

# ---------------------------------------------------------------- 现场测试
# 需要真实仿真器，故意不注册进 ctest
add_executable(test_live test_live.cpp)
target_link_libraries(test_live PRIVATE rosmaster::rosmaster)

add_executable(test_stress test_stress.cpp)
target_link_libraries(test_stress PRIVATE rosmaster::rosmaster)

# 显示窗口冒烟测试：会真的开窗，只能手动跑
if (BUILD_VIEW)
    add_executable(test_view test_view.cpp)
    target_link_libraries(test_view PRIVATE rosmaster::view)

    # 端到端：连车 + 建图 + 实时显示（模拟器在的时候跑）
    add_executable(test_mapping test_mapping.cpp)
    target_link_libraries(test_mapping PRIVATE rosmaster::view)
    target_compile_definitions(test_mapping PRIVATE TEST_OUT_DIR="testdata/out")

    # 开环建图实验：纯定时驱动 + 只用公开 API 建图，最后拿真值图打分
    add_executable(test_map_openloop test_map_openloop.cpp)
    target_link_libraries(test_map_openloop PRIVATE rosmaster::view)
endif()
