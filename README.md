# MAPF Evaluation Framework

This repository contains a comprehensive framework for **evaluating and comparing Multi-Agent Path Finding (MAPF) algorithms** in 2D simulation environments based on **ROS 2 Humble**, **Flatland**, and **POGEMA**.

The project was developed as part of a research thesis on the performance analysis of different approaches to multi-robot path planning in complex scenarios (warehouses, offices, labyrinths).

## Main Features

- **Multi-robot simulations in ROS 2** with Nav2 and Flatland.  
- **Benchmarking on POGEMA** for comparison with standardized MAPF environments.  
- **Support for various algorithms** (A\*, Prioritized Planning, CBS).  
- **Automated evaluation metrics**: makespan, average time, conflicts, mission success.  
- **Realistic set of maps**: warehouse, office, maze, arena, cumberland.  
- **Dynamic robot and obstacle management**.  
- **RViz2 interface for visualization**.  

## Installation

### 1. System dependencies

```bash
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update
sudo apt upgrade
sudo apt install ros-humble-desktop ros-dev-tools
```

### 2. Bashrc file

```bash

source ~/ros_workspace/install/setup.bash
export TURTLEBOT3_MODEL=waffle
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 
export ROS_LOCALHOST_ONLY=0
# essential commands for distributed communication


source /usr/share/colcon_cd/function/colcon_cd.sh
export _colcon_cd_root=/opt/ros/humble/

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

### 3. ROS2 Packages

```bash
sudo apt install ros-humble-rmw-cyclonedds-cpp
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup
sudo apt install ros-humble-rviz2 ros-humble-tf2-ros ros-humble-tf2-tools
sudo apt-get install liblua5.1-0-dev
sudo apt install ros-humble-spatio-temporal-voxel-layer
```

### 4. Python dependences

```bash
sudo apt install python3-pip
pip3 install psutil pandas matplotlib seaborn
pip3 install transform3d
pip3 install pogema pogema-toolbox
```

## Tools used

- **ROS 2 Humble** → main robotic middleware.
- **Nav2 (Navigation2)** → navigation stack for path planning and control.
- **Flatland** → lightweight 2D simulator for multi-robot scenarios.
- **RViz2**→ real-time visualization.
- **TF2** → frame transformations between robot and map.
- **Spatio-Temporal Voxel Layer** → management of dynamic cost maps.
- **POGEMA** → standard benchmark for MAPF in grids.
- **Python** (pandas, matplotlib, seaborn, psutil) → analysis and visualization of results.
  
## Building the environment

```bash

bash compile_environment.sh
```

## Running the program

```bash

bash run_mapf_evaluation.sh | grep graph_navigator
```


## Running the program on multiple machine

```bash

bash run_multiple_robot_remote.sh
```

## Running python evaluation

```bash

python3 evaluate_mapf.py
```

## 📚 Documentation

The detailed documentation of each component can be found in the [docs/](docs/) folder:

[Flatland](docs/Flatland_Documentation.md)

[Graph Navigator](docs/Graph_Navigator_Documentation.md)

[MAPF Planner](docs/MAPF_Planner_Documentation.md)

[Multi Machine Documentation](docs/Multi_Machine_Documentation.md)



## References


- ROS 2 Humble: https://docs.ros.org/en/humble

- Nav2: https://navigation.ros.org

- Flatland Simulator: https://github.com/avidbots/flatland

- Flatland ROS2 quickstart: https://github.com/BerserkingIdiot/flatland_quick_start_ros2

- POGEMA: https://github.com/AIRI-Institute/pogema
