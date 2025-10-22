# Multi-Machine MAPF Setup Documentation

## Overview

This documentation explains the distributed multi-machine architecture for MAPF (Multi-Agent Path Finding) evaluation using ROS2 Humble and Flatland simulator. The system allows running multiple Nav2 instances across different machines, enabling scalable robot swarm coordination and evaluation.

## Table of Contents


- [Components Overview](#components-overview)
- [Multi-Machine Communication Protocol](#multi-machine-communication-protocol)
- [Deployment Scenario](#deployment-scenario)
- [Setup and Configuration](#setup-and-configuration)



## Components Overview

### 1. Master Machine Components

#### GraphNavigator (Main Coordinator)
- **Purpose**: Central MAPF coordination and planning
- **Responsibilities**:
  - Global path planning for all robots
  - External robot registration handling
  - Mission coordination and synchronization
  - Metrics aggregation and analysis
- **Location**: Primary machine running Flatland simulation

#### Local Robot Management
- **Purpose**: Direct control of robots on the master machine
- **Components**: Local Nav2 stacks, robot state management
- **Integration**: Direct ROS2 communication with GraphNavigator

### 2. Slave Machine Components

#### RobotRegister
- **Purpose**: Automatic registration of remote robots with the master coordinator
- **Key Features**:
  - Automatic pose initialization from configuration files
  - Robust registration protocol with retry mechanism
  - Health monitoring and status reporting
- **Location**: One per slave machine

#### ExternalPathExecutor
- **Purpose**: Path execution for individual remote robots
- **Key Features**:
  - Nav2 action client integration
  - Coordinated wait point management
  - Real-time metrics reporting
- **Location**: One per remote robot



## Multi-Machine Communication Protocol

### Registration Phase

```mermaid
sequenceDiagram
    participant SM as Slave Machine
    participant RR as RobotRegister
    participant GN as GraphNavigator
    participant MM as Master Machine
    
    SM->>RR: Initialize with robot_names
    RR->>RR: Load initial poses
    RR->>RR: Setup pose subscriptions
    RR->>RR: Wait for robots to be ready
    
    Note over RR: All robots initialized and localized
    
    RR->>GN: Registration Request
    Note right of RR: {"action": "register_additional_robots",<br/>"robots": ["robot_2", "robot_3"],<br/>"poses": {...}}
    
    GN->>GN: Validate and add robots
    GN->>RR: Registration Confirmation
    Note left of GN: {"action": "registration_confirmed",<br/>"registered_robots": [...],<br/>"total_robots": N}
    
    RR->>RR: Update robot states to REGISTERED
```

### Mission Execution Phase

```mermaid
sequenceDiagram
    participant GN as GraphNavigator
    participant EPE as ExternalPathExecutor
    participant Nav2
    participant Robot
    
    Note over GN: Planning Phase Complete
    
    GN->>EPE: Path Command
    Note right of GN: {"action": "execute_path",<br/>"robot": "robot_2",<br/>"segments": [...],<br/>"wait_points": {...},<br/>"mission_id": "mission_123"}
    
    EPE->>EPE: Process segments and waits
    EPE->>Nav2: Send waypoint goals
    
    loop For each segment
        Nav2->>Robot: Navigate to waypoints
        Robot->>Nav2: Navigation feedback
        Nav2->>EPE: Segment completion
        
        alt Wait point reached
            EPE->>EPE: Execute wait duration
            EPE->>GN: State feedback (WAITING)
        end
        
        EPE->>GN: State feedback (NAVIGATING)
        EPE->>GN: Metrics update
    end
    
    EPE->>GN: Mission complete (REACHED_TARGET)
    Note right of GN:{"action": "metrics_update",<br/>"mission_id":"mission_123",<br/>"robot_id":"robot1",<br/>"event_type": goal_reached,<br/>"data": data}
    EPE->>GN: Final metrics
```



## Deployment Scenario

### Scenario : Single Master + Multiple Slaves

```mermaid
graph LR
    subgraph "Master (Machine A)"
        M[GraphNavigator<br/>Flatland<br/>robot_0, robot_1]
    end
    
    subgraph "Slave 1 (Machine B)"
        S1[robot_2, robot_3]
    end
    
    subgraph "Slave 2 (Machine C)"
        S2[robot_4, robot_5]
    end
    
    M -.->|ROS2 Network| S1
    M -.->|ROS2 Network| S2
```

**Use Case**: Large-scale MAPF evaluation with computational load distribution

**Configuration**:
```yaml
# Master machine
robot_names: ["robot_0", "robot_1"]
accept_additional_robots: true

# Slave machine 1
robot_names: ["robot_2", "robot_3"]
start_index: 2
num_robots: 2

# Slave machine 2  
robot_names: ["robot_4", "robot_5"]
start_index: 4
num_robots: 2
```



## Setup and Configuration

### Prerequisites

```bash


# Network setup - ensure ROS2 domain and localhost
export ROS_DOMAIN_ID=42 # equals on every machine
export ROS_LOCALHOST_ONLY=0 #where to publish topic, 0 -> Net, 1 -> Only localhost
```

### Master Machine Setup

```bash
# 1. Start Flatland simulation
ros2 launch mapf_evaluation flatland_rviz.launch.py \
    world_path:=warehouse \
    algorithm:=cbs \
    collect_metrics:= true \
    num_obstacles := 5 \
    ... \
    min_num_robots_for_planning := 6 # Local + External Robots\ 
    
```

### Slave Machine Setup

```bash
# Launch remote robots
ros2 launch mapf_evaluation multi_robot_remote.launch.py \
    world_path:=warehouse # Same as Master \ 
    num_robots:=2 # Number of robots to launch on this machine \ 
    start_index:=2 # Start index \ 
    use_sim_time:=true
```





### Metrics Synchronization

The system maintains real-time metrics across all machines:

MetricsEvent Types
The system defines specific event types for different phases of robot operation:

```python

class MetricsEvent:
    MISSION_START = "mission_start"
    NAVIGATION_PROGRESS = "navigation_progress" 
    NAVIGATION_FAILURE = "navigation_failure"
    WAIT_START = "wait_start"
    GOAL_REACHED = "goal_reached"
    MISSION_FAILED = "mission_failed"
```

Metrics Event Flow

```mermaid

sequenceDiagram
    participant EPE as ExternalPathExecutor
    participant GN as GraphNavigator
    participant MC as MetricsCollector
    
    Note over EPE: Mission begins
    EPE->>GN: MISSION_START
    activate GN
    GN->>MC: Initialize mission metrics
    
    loop During Navigation
        EPE->>GN: NAVIGATION_PROGRESS
        GN->>MC: Update real-time metrics
        
        
        alt Wait point reached
            EPE->>GN: WAIT_START
            Note right of EPE: Robot waits for coordination
        end
        
        alt Navigation fails
            EPE->>GN: NAVIGATION_FAILURE
            GN->>MC: Record failure
        end
    end
    
    alt Mission successful
        EPE->>GN: GOAL_REACHED
        GN->>MC: Record completion metrics
    else Mission failed
        EPE->>GN: MISSION_FAILED
        GN->>MC: Record failure reason
    end
    
    deactivate GN
    Note over MC: Save mission data to file
```