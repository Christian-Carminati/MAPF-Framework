# Flatland Documentation

## Overview

This document provides a complete guide to using Flatland in the context of the MAPF (Multi-Agent Path Finding) evaluation project on ROS2 Humble. Flatland is a high-performance 2D simulator designed for simulating multi-robot systems in complex environments.



## Flatland Structure

```
├── flatland_models/          # Models of robot and obstacles
├── flatland_worlds/          # Simulation environments
```

## Modelli Flatland

The models define the physical and sensor characteristics of the robots and objects in the simulation.

### Available Model Types

#### Robot Model
- **serp[1-20]_namespaced.model.yaml**: Numbered models for multi-robot simulations
- Use [Generate_yaml](../scripts/lib/generate_yaml.py) to create more robots, or changing all

#### Static Obstacles
- **box.model.yaml** / **box_large.model.yaml**: Rectangular obstacles
- **cylinder.model.yaml** / **cylinder_large.model.yaml** / **cylinder_small.model.yaml**: Cylindrical obstacles

#### Dynamic Obstacles
- **dynamic_obstacle.model.yaml**: Obstacles that can move during the simulation

### Structure of a Model

```yaml

body:
  name: "robot_body"
  type: "dynamic"
  color: [1, 0, 0, 1]  # RGBA
  footprints:
    - type: "polygon"
      points: [[-0.2, -0.2], [0.2, -0.2], [0.2, 0.2], [-0.2, 0.2]]
  
plugins:
  - type: "DiffDrive"
    name: "diff_drive"
   
```

### Available Plugins

- **DiffDrive**: Differential control for robots with wheels
- **Lidar**: Laser sensor for environment perception
- **ModelTfPublisher**: Publishes transformations of models to ROS TF
- **Bumper**: Contact sensor

## Flatland Worlds

The worlds define the complete simulation environment with maps, obstacles, and initial positions of the robots.


### Structure of a World

```yaml
# world.yaml esempio
properties:
  update_rate: 200.0
  step_size: 0.005
  show_viz: true

layers:
  - name: "static"
    map: "map.yaml"
    color: [0, 0, 0, 1]

models:
  - name: "robot_0"
    model: "serp_namespaced.model.yaml"
    namespace: ""
    pose: [1.0, 1.0, 0.0]
```

### Associated Files with Worlds

- **world.yaml**: Main world configuration file
- **map.yaml**: Map metadata (resolution, origin)
- **map.graph**: Pre-calculated navigation graph (Pogema or Voronoi)
- **robots_origin.json**: Initial positions of the robots
- **robots_goal.json**: Goals of the robots (if available)
- **robot_navigation.rviz**: RViz configuration specific to the world

