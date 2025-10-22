# Graph Navigator - MAPF Coordination System

## Overview

The `GraphNavigator` is the main coordinator of the MAPF (Multi-Agent Path Finding) system that manages coordinated path planning and execution for multiple robots in Flatland environment on ROS2 Humble. The system supports both local and external robots distributed across multiple machines.

## Table of Contents

- [System Architecture](#system-architecture)
- [Main Components](#main-components)
- [Execution Flow](#execution-flow)
- [Multi-Machine Communication](#multi-machine-communication)
- [State Management](#state-management)
- [Configuration Parameters](#configuration-parameters)
- [Metrics and Performance](#metrics-and-performance)

## System Architecture

The system is designed with a modular architecture that separates responsibilities:

```mermaid
graph TB
    %% ========= MAIN COORDINATOR =========
    subgraph GraphNavigator["Graph Navigator (Coordinator)"]
        GN([GraphNavigator Node])
        PC{{Planning Coordinator}}
        EC{{Execution Coordinator}}
    end
    
    %% ========= ROBOT MANAGEMENT =========
    subgraph RobotMgmt["Robot Management"]
        RM{{RobotManager}}
        RS[(RobotStates)]
        PE([PathExecutor])
    end
    
    %% ========= PATH PLANNING =========
    subgraph PathPlanning["Path Planning"]
        MP[[MAPF Planner]]
        GS[[Goal Selector]]
        GR[(Graph Loader)]
    end
    
    %% ========= METRICS & MONITORING =========
    subgraph Monitoring["Metrics & Monitoring"]
        MC[(MetricsCollector)]
        FB((Feedback Handler))
    end
    
    %% ========= ROBOTS =========
    subgraph LocalRobots["Local Robots"]
        R1>Robot_0]
        R2>Robot_1]
        RN>Robot_N]
    end
    
    subgraph ExternalRobots["External Robots"]
        E1[/External_Robot_1/]
        E2[/External_Robot_2/]
    end
    
    %% ========= CONNECTIONS =========
    GN --> RM
    GN --> PC
    GN --> EC
    
    RM --> RS
    RM --> PE
    
    PC --> MP
    PC --> GS
    
    GN --> MC
    GN --> FB
    
    PE --> R1
    PE --> R2
    PE --> RN
    
    GN <--> E1
    GN <--> E2
    
    GR --> MP

```

## Main Components

### 1. GraphNavigator (Main Coordinator)

**Responsibilities:**
- Overall MAPF system coordination
- Multi-machine communication management
- Local and external robot synchronization
- Planning-execution cycle orchestration

**Key Features:**

- Support for robots distributed across multiple machines
- Automatic external robot registration handling
- Coordinated timer for periodic replanning

### 2. RobotManager

**Responsibilities:**
- State management for all robots (local + external)
- Interface with Nav2 navigation clients
- Initial pose publication
- AMCL position update callbacks

**Functionality:**
```python
# Local and external robot management
local_robot_names = ["robot_0", "robot_1"]  # Robots on this machine
external_robots = ["robot_2", "robot_3"]    # Robots on other machines
all_robot_names = local_robot_names + external_robots
```

### 3. MAPFPlanner

**Responsibilities:**
- Coordinated path planning using MAPF algorithms
- Support for different algorithms (A*, CBS, pp)
- Spatio-temporal conflict management
- Trajectory optimization

**Supported Algorithms:**
- **A\***: Classic shortest path planning
- **CBS**: Conflict-Based Search for conflict resolution
- **pp**: Prioritized Planning with support for reservations and replanning

### 4. PathExecutor

**Responsibilities:**
- Coordinated execution of planned paths
- Wait point management for synchronization
- Navigation status monitoring
- Navigation error handling

**Execution Algorithm:**
```python
def process_path_with_waits(self, path):
    segments = []  # Consecutive node pairs
    wait_points = {}  # Nodes where to wait
    wait_durations = {}  # Wait duration per node
    
    # Convert path to navigable segments
    for i in range(len(path) - 1):
        segments.append([path[i], path[i+1]])
    
    return segments, wait_points, wait_durations
```

### 5. GoalSelector

**Responsibilities:**
- Intelligent goal selection for robots
- Support for different selection strategies
- Workload balancing

**Available Strategies:**
- **RandomGoalStrategy**: Random goal selection
- **PrefixedGoalStrategy**: Goals from configuration file
- **FarthestGoalStrategy**: Distance maximization
- **EquidistantGoalStrategy**: Equitable goal distribution

### 6. MAPFMetricsCollector

**Responsibilities:**
- Real-time performance metrics collection
- MAPF algorithm efficiency analysis
- Data persistence for post-analysis
## Execution Flow

### 1. System Initialization

```mermaid
sequenceDiagram
    participant Main
    participant GN as GraphNavigator
    participant RM as RobotManager

    Main->>GN: __init__()
    GN->>GN: declare_parameters()
    GN->>GN: load_graph()
    GN->>RM: setup_robot_interfaces()
    GN->>RM: load_initial_poses()
    GN->>GN: setup_subscriptions()
    GN->>GN: create_timers()
```

### 2. Coordination Cycle

```mermaid
sequenceDiagram
    participant Timer
    participant GN as GraphNavigator
    participant RM as RobotManager
    participant MP as MAPFPlanner
    participant PE as PathExecutor
    
    Timer->>GN: coordinated_planning_timer()
    GN->>GN: check_is_planning()
    GN->>RM: get_robot_states()
    
    alt All robots ready
        GN->>GN: coordinated_planning()
        GN->>GN: find_current_positions()
        GN->>GN: select_goals()
        GN->>MP: plan_paths(positions, goals)
        MP-->>GN: return paths
        GN->>PE: execute_path(robots, paths)
    else Robots not ready
        GN->>GN: skip_planning()
    end
```

### 3. Path Execution

```mermaid
sequenceDiagram
    participant GN as GraphNavigator
    participant PE as PathExecutor
    participant Nav2
    participant Robot
    
    GN->>PE: execute_path(robots, paths)
    PE->>PE: process_path_with_waits()
    
    loop For each robot segment
        PE->>Nav2: send_waypoint_goal()
        Nav2->>Robot: navigate_to_waypoint()
        Robot-->>Nav2: navigation_result()
        Nav2-->>PE: goal_completed()
        
        alt Wait required
            PE->>PE: wait(duration)
        end
        
        PE->>PE: send_next_segment()
    end
```

## Multi-Machine Communication

### Registration Protocol

The system supports robots distributed across multiple machines through a ROS2 topic-based communication protocol:

```json
{
    "action": "register_additional_robots",
    "robots": ["robot_2", "robot_3"],
    "poses": {
        "robot_2": {"x": 1.0, "y": 2.0, "theta": 0.0},
        "robot_3": {"x": 3.0, "y": 4.0, "theta": 1.57}
    }
}
```

### Coordination Topics

- **`/graph_navigator_node/register_robots`**: External robot registration
- **`/graph_navigator_node/coordination`**: Command sending to external robots  
- **`/graph_navigator_node/state_feedback`**: State feedback from external robots
- **`/graph_navigator_node/metrics_feedback`**: Metrics from external robots

### Distributed State Management

```python
def handle_state_feedback(self, msg):
    """Handle state updates from external robots"""
    data = json.loads(msg.data)
    robot = data.get("robot")
    state_str = data.get("state")
    segment_index = data.get("segment_index", 0)
    
    self.robot_manager.robot_states[robot]['state'] = RobotState[state_str]
    self.robot_manager.robot_states[robot]['current_segment_index'] = segment_index
```

## State Management

### Robot States

```python
class RobotState(Enum):
    UNKNOWN = "unknown"
    READY = "ready"                 # Ready for new mission
    NAVIGATING = "navigating"       # Moving towards goal
    WAITING = "waiting"             # Waiting for coordination
    REACHED_TARGET = "reached_target"  # Goal reached
    FAILED = "failed"               # Navigation failed

```

### State Transitions

```mermaid
stateDiagram-v2
    [*] --> UNKNOWN
    UNKNOWN --> READY: initialize
    READY --> NAVIGATING: start_navigation
    NAVIGATING --> WAITING: wait_required
    WAITING --> NAVIGATING: wait_complete
    NAVIGATING --> REACHED_TARGET: goal_reached
    NAVIGATING --> FAILED: navigation_error
    REACHED_TARGET --> READY: new_mission
    FAILED --> READY: recover
```

### Robot State Structure

```python
robot_state = {
    'state': RobotState.READY,
    'current_position': Pose(),
    'current_mission_id': str,
    'current_segment_index': int,
    'segments': List[List[int]],
    'wait_nodes': Dict[int, float],
    'wait_durations': Dict[int, float],
    'total_segments': int,
    'path_start_time': float,
    'planning_attempts': int
}
```

## Configuration Parameters

### Main Parameters

```yaml
# Robot configuration
robot_names: ["robot_0", "robot_1", "robot_2"]
graph_file: "path/to/map.graph"
initial_poses_file: "path/to/robots_origin.json"
goals_file: "path/to/robots_goal.json"

# Planning parameters
algorithm: "cbs"  # astar, cbs, pp
max_planning_attempts: 3
replanning_interval: 5.0
min_num_robots_for_planning: 6

# Execution parameters
wait_time_per_step: 5.0
velocity_estimation_window: 10

# Multi-machine support
accept_additional_robots: true

# Metrics collection
collect_metrics: true
world_path: "warehouse"
```

### MAPF Algorithm Configuration

```python
# A* Configuration
algorithm_config = {
    "astar": {
        "heuristic": "manhattan",
        "weight": 1.0
    },
    "cbs": {
        "conflict_resolution": "first_conflict",
        "max_cost": 1000
    },
    "pp": {
        "safe_intervals": True,
        "dynamic_obstacles": True
    }
}
```

## Metrics and Performance

### Collected Metrics

1. **Planning:**
   - Planning time per mission
   - Number of expanded nodes
   - Conflicts resolved
   - Planning success/failure

2. **Execution:**
   - Total mission time
   - Distance traveled per robot
   - Average velocity

3. **Coordination:**
   - Wait time for synchronization
   - Collisions avoided
   - Throughput efficiency
   - Computational resource usage

### Metrics Data Structure

```json
{
    "mission_id": "mission_1_1757949863",
    "algorithm": "cbs",
    "scenario_type": "warehouse",
    "robots": ["robot_0", "robot_1", "robot_2"],
    "planning": {
        "time": 1.234,
        "success": true,
        "nodes_expanded": 1542,
        "conflicts_resolved": 23
    },
    "execution": {
        "total_time": 45.67,
        "robots": {
            "robot_0": {
                "distance_traveled": 12.34,
                "average_velocity": 0.27,
                "path_length": 15,
                "goal_reached": true
            }
        }
    }
}
```




## Extensibility

### Adding New Algorithms

```python
class NewMAPFStrategy(MAPFStrategy):
    def plan_paths(self, starts, goals, scenario_info):
        # Custom algorithm implementation
        return paths
```

### New Goal Selection Strategies

```python
class CustomGoalStrategy(GoalStrategy):
    def select_goals(self, robot_manager, robots, positions, nodes):
        # Custom goal selection logic
        return goals
```

### Metrics Plugins

```python
class CustomMetricsPlugin:
    def collect_custom_metrics(self, mission_data):
        # Additional metrics collection
        return custom_metrics
```

This system provides a solid and scalable foundation for evaluating MAPF algorithms in realistic simulated environments, with support for multi-machine distributions and comprehensive performance metrics collection.