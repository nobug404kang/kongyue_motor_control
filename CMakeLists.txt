cmake_minimum_required(VERSION 3.10)

project(motor_project)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(read_motor_angle
    read_angle_main.cpp
    motor_protocol.cpp
)

target_include_directories(read_motor_angle PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

add_executable(control_motor_position
    control_position_main.cpp
    motor_protocol.cpp
)

target_include_directories(control_motor_position PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

if(UNIX AND NOT APPLE)
    target_link_libraries(read_motor_angle PRIVATE pthread)
    target_link_libraries(control_motor_position PRIVATE pthread)
endif()