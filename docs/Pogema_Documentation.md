# POGEMA Benchmark and Converter Tools

## Overview

The POGEMA toolkit consists of two main components for Multi-Agent Path Finding (MAPF) evaluation:

- **POGEMA Generator**: Benchmarking tool for testing MAPF algorithms in POGEMA environments
- **POGEMA Converter**: Utility for converting POGEMA scenarios to Flatland/MapfEvaluation workspace format

These tools enable comprehensive MAPF algorithm evaluation and cross-platform scenario sharing between different simulation environments.

## Table of Contents

- [System Architecture](#system-architecture)
- [POGEMA Generator](#pogema-generator)
- [POGEMA Converter](#pogema-converter)
- [Workflow Integration](#workflow-integration)
- [Configuration Parameters](#configuration-parameters)
- [Usage Examples](#usage-examples)
- [Output Formats](#output-formats)

## System Architecture

The toolkit integrates with existing MAPF evaluation infrastructure:

```mermaid
graph TB
    %% ========= POGEMA ENVIRONMENT =========
    subgraph POGEMA["POGEMA Environment"]
        PE[POGEMA Engine]
        GC[GridConfig]
        AM[AnimationMonitor]
    end
    
    %% ========= GENERATOR COMPONENTS =========
    subgraph Generator["POGEMA Generator"]
        PS[PogemaSimulator]
        AR[AlgorithmRunner]
        MP[MAPF Planners]
    end
    
    %% ========= CONVERTER COMPONENTS =========
    subgraph Converter["POGEMA Converter"]
        SC[Scenario Converter]
        GS[Graph Scaler]
        FM[File Managers]
    end
    
    %% ========= ALGORITHMS =========
    subgraph Algorithms["MAPF Algorithms"]
        CBS[CBS Algorithm]
        PP[Prioritized Planning]
        AS[A* Search]
    end
    
    %% ========= OUTPUT FORMATS =========
    subgraph Outputs["Output Formats"]
        BM[Benchmark JSON]
        FL[Flatland Workspace]
        PGM[PGM Maps]
        YAML[YAML Configs]
    end
    
    %% ========= CONNECTIONS =========
    PE --> PS
    GC --> PE
    AM --> PE
    
    PS --> AR
    AR --> MP
    
    PE --> SC
    SC --> GS
    GS --> FM
    
    MP --> CBS
    MP --> PP
    MP --> AS
    
    PS --> BM
    SC --> FL
    SC --> PGM
    SC --> YAML
```

## POGEMA Generator

### Overview

The POGEMA Generator (`pogema_generator.py`) is a comprehensive benchmarking tool that evaluates MAPF algorithms in POGEMA simulation environments. It provides detailed performance metrics, execution analysis, and system resource monitoring.

### Core Components

#### 1. PogemaAlgorithmRunner

**Responsibilities:**
- MAPF algorithm execution coordination
- Grid-to-graph conversion for planners
- Path planning and coordinate mapping
- Performance metrics collection

**Key Features:**
```python
class PogemaAlgorithmRunner:
    def __init__(self, algorithm_name: str = "cbs"):
        self.algorithm_name = algorithm_name
        
    def plan_paths(self, env, agents_positions, targets):
        # Grid to graph conversion
        # Algorithm execution  
        # Coordinate system mapping (row, col) format
        # Performance metric calculation
        return planned_paths, planning_metrics
```

#### 2. PogemaSimulator

**Responsibilities:**
- Complete benchmark orchestration
- Environment setup and management
- Execution simulation with planned paths
- Results compilation and export

**Simulation Flow:**

```mermaid
sequenceDiagram
    participant Main
    participant PS as PogemaSimulator
    participant AR as AlgorithmRunner
    participant POGEMA as POGEMA Environment
    participant MP as MAPFPlanner
    
    Main->>PS: run_benchmark()
    PS->>POGEMA: create_environment()
    POGEMA-->>PS: return env, obs, info
    
    PS->>PS: extract_positions_targets()
    PS->>AR: plan_paths()
    AR->>AR: grid_to_graph_conversion()
    AR->>MP: execute_algorithm()
    MP-->>AR: return planned_paths
    AR-->>PS: return paths, metrics
    
    PS->>PS: simulate_execution()
    loop Execution Steps
        PS->>POGEMA: env.step(actions)
        POGEMA-->>PS: obs, rewards, done
    end
    
    PS->>PS: compile_results()
    PS-->>Main: return benchmark_results
```

### Coordinate System Handling

The generator correctly handles POGEMA's coordinate system:

```python
def _grid_to_graph(self, grid: np.ndarray) -> Dict:
    """Convert POGEMA grid (row, col) to graph representation"""
    # POGEMA uses (row, col) convention
    for r in range(height):
        for c in range(width):
            if grid[r, c] == 0:  # Free cell
                self._pos2id[(r, c)] = node_id
                self._id2pos[node_id] = (r, c)

def _position_to_action(self, current_pos, next_pos) -> int:
    """Convert position movement to POGEMA action"""
    dr = next_pos[0] - current_pos[0]  # row difference
    dc = next_pos[1] - current_pos[1]  # col difference
    
    # POGEMA action mapping
    if dr == -1 and dc == 0: return 1    # Up
    elif dr == 1 and dc == 0: return 2   # Down  
    elif dr == 0 and dc == -1: return 3  # Left
    elif dr == 0 and dc == 1: return 4   # Right
    else: return 0                        # Stay
```

## POGEMA Converter

### Overview

The POGEMA Converter (`pogema_converter.py`) transforms POGEMA scenarios into Flatland/MapfEvaluation workspace format, enabling cross-platform algorithm testing and evaluation.

### Core Components

#### 1. Scenario Conversion

**Grid Processing:**
```python
def convert_pogema_from_config(config: GridConfig, out_dir, map_name, resolution):
    # Create POGEMA environment
    env = pogema_v0(grid_config=config)
    
    # Extract environment data
    obstacles = env.unwrapped.grid.get_obstacles()
    agents_positions = env.unwrapped.grid.get_agents_xy()
    targets = env.unwrapped.grid.get_targets_xy()
    
    # Convert to Flatland format
    grid = np.where(obstacles == 0, 255, 0).astype(np.uint8)
    return {'grid': grid, 'starts_goals': starts_goals}
```

#### 2. Graph Generation

**Scaled Centered Nodes:**
```python
def write_map_graph_scaled_centered(small_grid, out_dir, resolution, scale=1):
    """Generate graph with nodes centered in scaled cells"""
    for i in range(h):
        for j in range(w):
            if small_grid[i, j] == 255:  # Free cell
                # Center node in scaled block
                center_i = i * scale + scale // 2
                center_j = j * scale + scale // 2
                
                # Dual mapping: logical + pixel coordinates
                id_map[(i, j)] = nid          # logical coordinates
                id_map[(center_i, center_j)] = nid  # pixel coordinates
```

#### 3. File Generation Pipeline

```mermaid
flowchart TD
    A[POGEMA Config] --> B[Environment Creation]
    B --> C[Grid Extraction]
    C --> D[Coordinate Mapping]
    D --> E[PGM Generation]
    D --> F[Graph Generation]
    D --> G[YAML Creation]
    
    E --> H[map.pgm]
    F --> I[map.graph]
    G --> J[map.yaml]
    G --> K[world.yaml]
    
    D --> L[Position Processing]
    L --> M[robots_origin.json]
    L --> N[robots_goal.json]
    
    subgraph "Output Files"
        H
        I
        J
        K
        M
        N
    end
```

### Scaling and Resolution

The converter supports automatic upscaling for compatibility:

```python
# Calculate scaling if map is too small
h, w = grid.shape
scale = 1
if max(w, h) < min_size:
    scale = int((min_size + max(w, h) - 1) // max(w, h))
    
    # Upscale using nearest neighbor
    img_up = img.resize((new_w, new_h), resample=Image.NEAREST)
```

## Workflow Integration

### Complete Evaluation Pipeline

```mermaid
graph LR
    A[Scenario Definition] --> B[POGEMA Generation]
    B --> C[Algorithm Benchmarking]
    C --> D[Results Analysis]
    
    B --> E[POGEMA Conversion]
    E --> F[Flatland Testing]
    F --> G[Cross-Platform Validation]
    
    D --> H[Performance Reports]
    G --> H
```

### Multi-Algorithm Comparison

```bash
# Generate benchmarks for different algorithms
python pogema_generator.py --algorithm cbs --num-agents 4 --grid-size 10
python pogema_generator.py --algorithm pp --num-agents 4 --grid-size 10
python pogema_generator.py --algorithm astar --num-agents 4 --grid-size 10

# Convert scenario for cross-platform testing
python pogema_converter.py --num-agents 4 --grid-size 10 --out workspace/
```

## Configuration Parameters

### POGEMA Generator Configuration

```yaml
# Algorithm settings
algorithm: "cbs"              # cbs, pp, astar
max_steps: 200               # Maximum execution steps
timeout: 30.0                # Planning timeout (seconds)

# Environment settings
num_agents: 4                # Number of agents
grid_size: 10                # Grid dimensions
seed: 6                      # Reproducibility seed
density: 0.3                 # Obstacle density

# Output settings
save_animations: true        # Generate SVG animations
collect_metrics: true        # Detailed metrics collection
```

### POGEMA Converter Configuration

```yaml
# Map settings
resolution: 0.05             # meters per pixel
min_size: 500               # Minimum output dimensions
scale_factor: auto          # Automatic or manual scaling

# Output format
map_name: "pogema_map"      # Base filename
out_dir: "converted/"       # Output directory

# Coordinate system
coordinate_origin: [0.0, 0.0, 0.0]  # Map origin
invert_y: true              # Y-axis inversion for Flatland
```

## Usage Examples

### Basic Benchmark Generation

```python
from pogema_generator import PogemaSimulator, create_warehouse_config

# Create configuration
config = create_warehouse_config(
    num_agents=4,
    size=10,
    seed=6,
    algorithm="cbs"
)

# Run benchmark
simulator = PogemaSimulator("cbs")
results = simulator.run_benchmark(
    config=config,
    scenario_name="warehouse_test"
)

print(f"Success Rate: {results['execution_metrics']['success_rate']:.2%}")
print(f"Planning Time: {results['planning_metrics']['planning_time']:.4f}s")
```

### Scenario Conversion

```python
from pogema_converter import convert_pogema_from_config

# Convert POGEMA scenario to Flatland
config = create_warehouse_config(num_agents=4, size=10, seed=6)
result = convert_pogema_from_config(
    config=config,
    out_dir="flatland_workspace/",
    map_name="converted_map",
    resolution=0.05
)

print(f"Converted {result['num_agents']} agents")
print(f"Grid size: {result['grid'].shape}")
```

### Custom Grid Loading

```python
# Use custom grid file
from pathlib import Path

grid_path = Path("benchmarks/custom_map.grid")
results = simulator.run_benchmark(
    config=None,  # No predefined config
    scenario_name="custom_scenario",
    path=grid_path
)
```

## Output Formats

### Benchmark Results (JSON)

```json
{
    "mission_info": {
        "mission_id": "mission_pogema_1757949863",
        "algorithm": "cbs",
        "scenario_type": "warehouse",
        "num_robots": 4,
        "timestamp": 1757949863.45
    },
    "planning_metrics": {
        "planning_time": 1.234,
        "planning_success": true,
        "nodes_expanded": 1542,
        "conflicts_resolved": 23,
        "makespan_planned": 15,
        "sum_of_costs_planned": 48
    },
    "execution_metrics": {
        "total_steps": 18,
        "successful_agents": 4,
        "success_rate": 1.0,
        "collisions": 0,
        "timeout": false
    },
    "system_metrics": {
        "peak_memory_mb": 45.2,
        "cpu_usage_avg": 15.8
    }
}
```

### Flatland Workspace Structure

```
workspace/
├── map.pgm                 # Binary occupancy grid
├── map.yaml               # Map metadata
├── map.graph             # Graph representation
├── world.yaml            # Robot models and poses
├── robots_origin.json    # Starting positions
├── robots_goal.json      # Goal positions
└── start_goals.json      # Pixel coordinates
```

### Graph File Format

```
<num_nodes>
<width_pixels>
<height_pixels>
<resolution>
<origin_x>
<origin_y>

<node_id>
<x_pixel>
<y_pixel>
<num_neighbors>
<neighbor_id>
<direction>
<weight>
...
```

