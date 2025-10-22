colcon build --packages-select mapf_evaluation
source install/setup.bash
#ros2 launch flatland_quick_start_ros2 flatland_rviz_slam_namespace.launch.py
ros2 launch mapf_evaluation multi_robot_remote.launch.py   
#ros2 launch flatland_quick_start_ros2 flatland_rviz_single.launch.py
