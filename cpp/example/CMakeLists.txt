add_executable(minimal_demo minimal_demo.cpp)
target_link_libraries(minimal_demo PRIVATE rosmaster::rosmaster)

if (BUILD_VIEW)
    add_executable(mapview_demo mapview_demo.cpp)
    target_link_libraries(mapview_demo PRIVATE rosmaster::view)
endif()
