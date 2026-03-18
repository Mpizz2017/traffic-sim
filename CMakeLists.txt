cmake_minimum_required(VERSION 3.16)
project(TrafficSim)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(SFML 2.5 COMPONENTS graphics window system REQUIRED)

add_executable(traffic-sim
    main.cpp
    vehicle/Vehicle.cpp
    render/Renderer.cpp
)

target_include_directories(traffic-sim PRIVATE ${CMAKE_SOURCE_DIR})
target_link_libraries(traffic-sim sfml-graphics sfml-window sfml-system)
