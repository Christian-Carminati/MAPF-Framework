cmake_minimum_required(VERSION 3.5)
project(mapf_evaluation)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# rosidl_generate_interfaces(${PROJECT_NAME}
#   "msg/RobotState.msg"
#   "msg/PatrolPoint.msg"
#   "srv/UpdateIdleness.srv"
#   DEPENDENCIES std_msgs geometry_msgs
# )

# ament_export_dependencies(geometry_msgs sensor_msgs roscpp message_runtime)
include_directories(
  include
)

# ament_target_dependencies(rclcpp geometry_msgs sensor_msgs)

# Install launchfiles
install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}/
)

# Install assets
install(DIRECTORY flatland_worlds
    DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY flatland_models
    DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY rviz
    DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY params
    DESTINATION share/${PROJECT_NAME}/
    )


#ament_python_install_package(${PROJECT_NAME})
# Install Python executables

install()

install(
  DIRECTORY scripts/utils
  DESTINATION lib/${PROJECT_NAME}/
)

install(PROGRAMS 
  scripts/dynamics_obstacles.py
  scripts/get_graph.py
  scripts/graph_loader_node.py
  scripts/graph_navigator_node.py
  scripts/robot_register.py
  scripts/external_path_executor.py
  scripts/robot_states.py

  DESTINATION lib/${PROJECT_NAME}/
)

ament_package()