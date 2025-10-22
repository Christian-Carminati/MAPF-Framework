rosdep install -i --from-path src --rosdistro humble -y
nice -n 10 taskset -c 0-3 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
