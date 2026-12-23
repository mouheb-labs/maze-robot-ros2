cmake_minimum_required(VERSION 3.16)
project(maze_robot_sim)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(maze_node src/maze_node.cpp)
# The logic is shared with the ESP32 firmware.
target_include_directories(maze_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../firmware/maze_robot_esp32)
ament_target_dependencies(maze_node rclcpp geometry_msgs sensor_msgs std_msgs)

install(TARGETS maze_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/evaluate.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch worlds models maze DESTINATION share/${PROJECT_NAME})
ament_package()
