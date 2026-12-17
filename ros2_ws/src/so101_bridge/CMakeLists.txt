cmake_minimum_required(VERSION 3.8)
project(so101_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BridgeStatus.msg"
  "srv/SetMode.srv"
  DEPENDENCIES std_msgs
)

add_executable(bridge_node src/bridge_node.cpp)
ament_target_dependencies(bridge_node rclcpp sensor_msgs std_srvs)
target_include_directories(bridge_node PRIVATE include)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(bridge_node "${cpp_typesupport_target}")

install(TARGETS bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# Python hardware server (runs in the LeRobot env, not under ROS' python)
install(PROGRAMS scripts/so101_server.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY server/so101_server DESTINATION lib/${PROJECT_NAME}/so101_server_pkg
  PATTERN "__pycache__" EXCLUDE)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
