# Dynamic Obstacles - ROS2 Flatland

## Overview

System to manage deterministic dynamic obstacles that move randomly in Flatland environment. Spawns models that move autonomously with reproducible behavior using seed-based randomness for testing multi-robot algorithms.

## Architecture

```mermaid
graph LR
    Node[DynamicObstaclesNode] --> Spawn[Flatland Spawn]
    Node --> Cmd[cmd_vel topics] 
    Node --> TF[TF broadcasts]
    
    Spawn --> Obs[Dynamic Obstacles]
    Cmd --> Obs
    Obs --> Odom[odometry feedback]
    Odom --> Node
    
    Seed[Random Seed] -.-> Node
    Seed -.-> Spawn
    Seed -.-> Movement[Movement Logic]
```

## Core Components

### Node Core
- **Spawn**: Uses Flatland `SpawnModel` service with deterministic random poses
- **Movement**: Publishes `Twist` on `/cmd_vel` for each obstacle
- **Tracking**: Subscribes to `odometry` for real position feedback
- **TF**: Broadcasts transforms `map → odom` for obstacle frames
- **Determinism**: Seed-based randomness for reproducible scenarios

### Deterministic Initialization

**Seed configuration:**
```python
random_seed: -1  # -1 = auto-generate from timestamp
random_seed: 42  # Fixed seed for reproducible tests
```

**Auto-generated seed:**
```python
current_seed = int(time.time() * 1000) % (2**32)
random.seed(current_seed)
logger.info(f'Random seed auto-generato: {current_seed}')
```

**Spawn sequence:**
```python
# Pre-generate all initial states with seed
random.seed(self.current_seed)

for i in range(num_obstacles):
    x = random.uniform(bounds[0] + 1, bounds[2] - 1)
    y = random.uniform(bounds[1] + 1, bounds[3] - 1)
    theta = random.uniform(0, 2 * math.pi)
    
    # Pre-generate initial velocity
    speed = random.uniform(speed_range[0], speed_range[1])
    direction = random.uniform(0, 2 * math.pi)
    angular = random.uniform(-0.5, 0.5)
    
    initial_states.append({
        'x': x, 'y': y, 'theta': theta,
        'speed': speed, 'direction': direction, 'angular': angular
    })

# Spawn with pre-determined states
for i, state in enumerate(initial_states):
    spawn_obstacle_deterministic(name, state)
```

### Random Movement

**Deterministic velocity generation:**
```python
# Per-obstacle sub-seed for independent but reproducible behavior
sub_seed = (current_seed + obstacle_id * 1000) % (2**32)

# Save current random state
state = random.getstate()

# Use sub-seed
random.seed(sub_seed)
speed = random.uniform(0.1, 0.5)  # m/s
direction = random.uniform(0, 2 * math.pi)

vel.linear.x = speed * cos(direction)  
vel.linear.y = speed * sin(direction)
vel.angular.z = random.uniform(-0.5, 0.5)

# Restore random state
random.setstate(state)
```

**Direction changes:**
```python
# Deterministic decision for direction change
change_seed = (current_seed + obstacle_id * 1000 + timestamp) % (2**32)
random.seed(change_seed)

if random.random() < path_change_probability:
    obstacle['target_velocity'] = generate_random_velocity(obstacle_id)
```

**Smooth transitions:**
```python
# Low-pass filter to avoid jerky movements
v_new = v_old + α * (v_target - v_old)  # α = 0.1

smooth_vel.linear.x = current.x + 0.1 * (target.x - current.x)
smooth_vel.linear.y = current.y + 0.1 * (target.y - current.y)
smooth_vel.angular.z = current.z + 0.1 * (target.z - current.z)
```

## Boundary Management

**Elastic bounce on boundaries:**
```python
margin = 0.5

# Horizontal bounce
if pose.x <= bounds[0] + margin and vel.x < 0:
    vel.linear.x = abs(vel.linear.x)  # Bounce right
elif pose.x >= bounds[2] - margin and vel.x > 0:
    vel.linear.x = -abs(vel.linear.x)  # Bounce left

# Vertical bounce
if pose.y <= bounds[1] + margin and vel.y < 0:
    vel.linear.y = abs(vel.linear.y)  # Bounce up
elif pose.y >= bounds[3] - margin and vel.y > 0:
    vel.linear.y = -abs(vel.linear.y)  # Bounce down
```

**Bounds from map.yaml:**
```python
# Load map metadata
resolution = map_data['resolution']  # e.g., 0.05 m/pixel
origin = map_data['origin']          # [x, y, theta]

# Calculate world bounds from image dimensions
max_x = origin[0] + width * resolution
max_y = origin[1] + height * resolution

# Apply safety margin
margin = 1.0
bounds = [
    origin[0] + margin,  # min_x
    origin[1] + margin,  # min_y
    max_x - margin,      # max_x
    max_y - margin       # max_y
]
```

## Configuration Parameters

```yaml
dynamic_obstacles_node:
  ros__parameters:
    # Number of obstacles to spawn
    num_obstacles: 3
    
    # Path to obstacle model YAML file
    obstacle_model_file: '/path/to/obstacle.yaml'
    
    # World boundaries [min_x, min_y, max_x, max_y]
    # Auto-loaded from map if map_yaml_file is specified
    world_bounds: [0.0, 0.0, 20.0, 20.0]
    
    # Path to map.yaml for automatic boundary detection
    map_yaml_file: '/path/to/map.yaml'
    
    # Speed range for obstacles [min_speed, max_speed] in m/s
    obstacle_speed_range: [0.1, 0.5]
    
    # Probability of direction change per update cycle
    path_change_probability: 0.02
    
    # Delay before spawning obstacles (seconds)
    spawn_delay: 3.0
    
    # Update frequency for movement logic (Hz)
    update_frequency: 10.0
    
    # Random seed for reproducibility
    # -1 = auto-generate from timestamp
    # >= 0 = use specified seed for deterministic behavior
    random_seed: -1
```

## Obstacle State Management

**Obstacle data structure:**
```python
obstacles[name] = {
    'pose': Pose2D(x, y, theta),           # Current position
    'velocity': Twist(),                    # Current velocity (smoothed)
    'target_velocity': Twist(),             # Target velocity
    'last_direction_change': Time(),        # Last direction change timestamp
    'last_odom_update': Time(),            # Last odometry update
    'obstacle_id': int                      # Unique ID for deterministic sub-seed
}
```

## Topics and Services

**Published topics:**
- `/cmd_vel` - Velocity commands for each obstacle (type: `geometry_msgs/Twist`)

**Subscribed topics:**
- `odom` - Odometry feedback from obstacles (type: `nav_msgs/Odometry`)

**Service clients:**
- `/spawn_model` - Flatland service to spawn models (type: `flatland_msgs/SpawnModel`)
- `/delete_model` - Flatland service to delete models (type: `flatland_msgs/DeleteModel`)

**TF broadcasts:**
- `map → odom` - Transform for each obstacle frame at 20 Hz

## Determinism Guarantees

**Reproducible scenarios:**
1. **Fixed seed** → Same initial positions for all obstacles
2. **Per-obstacle sub-seeds** → Independent but reproducible behavior
3. **State preservation** → Random state saved/restored between operations
4. **Deterministic decisions** → Direction changes use timestamp-based sub-seeds



