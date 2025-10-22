# MAPF Planner - Documentation


---
## Summary
- Purpose of the module
- Main components
- Architecture diagram
- Simplified sequence (plan_paths)
- Detailed description of the components
- Critical points, suggestions and checklist for debugging

---
## Purpose
`mapf_planner.py` provides:
- implementations of different MAPF planners (A*, Prioritized Planning, CBS)
- utilities for detecting conflicts and injecting strategic waits (ConflictResolver)
- a unified interface (`MAPFPlanner`) that coordinates execution, conflict resolution, validation and fallback

---
## Main components
- Data classes
  - `Conflict`, `PlanningResult`, `CBSNode`
- Utilities
  - `PathAnalyzer`: path analysis, wait count, conflict detection (vertex/edge)
  - `BaseAStarSolver`: neighbors, heuristic, constraint control
- Planner
  - `BaseAStarPlanner`: A* independent for each robot
  - `PrioritizedPlanningMAPF`: Prioritized Planning with reservations and replanning
  - `CBSPlanner`: Conflict-Based Search
- Conflict resolution
  - `ConflictResolver`: normalizes paths, detects conflicts and injects strategic waits; provides fallback with staggered starts
- Frontend
  - `MAPFPlanner`: complete orchestration (strategy selection, conflict resolver, validation, fallback)

## Architecture Diagram
```mermaid
flowchart TB
  subgraph Utilities
    PA[PathAnalyzer]
    BAS[BaseAStarSolver]
  end

  subgraph Planners
    A[BaseAStarPlanner]
    PP[PrioritizedPlanningMAPF]
    CBS[CBSPlanner]
  end

  CR[ConflictResolver]
  MP[MAPFPlanner]

  PA --> CR
  BAS --> A
  BAS --> PP
  BAS --> CBS
  A --> MP
  PP --> MP
  CBS --> MP
  CR --> MP
```

---

## Simplified sequence: `MAPFPlanner.plan_paths`
```mermaid
sequenceDiagram
  participant Caller
  participant MAPFPlanner
  participant Strategy
  participant ConflictResolver
  participant PathAnalyzer

  Caller->>MAPFPlanner: plan_paths(starts, goals)
  MAPFPlanner->>Strategy: plan_paths(starts, goals)
  Strategy-->>MAPFPlanner: PlanningResult(paths, success)
  alt success && paths valid
    MAPFPlanner->>ConflictResolver: inject_strategic_waits(paths)
    ConflictResolver-->>MAPFPlanner: modified_paths
    MAPFPlanner->>PathAnalyzer: find_all_conflicts(modified_paths)
    PathAnalyzer-->>MAPFPlanner: conflicts_after
    MAPFPlanner->>MAPFPlanner: validate_path_solution(final_paths)
    MAPFPlanner-->>Caller: final_paths else failure or invalid
    MAPFPlanner->>ConflictResolver: create_fallback_paths_with_waits(...)
    ConflictResolver-->>MAPFPlanner: fallback_paths
    MAPFPlanner->>PathAnalyzer: validate
    MAPFPlanner-->>Caller: fallback_paths or None->
  end
```

---

## Details of responsibilities

### Path normalization
- Before detecting conflicts, paths are "normalized" by extending them to the same length by repeating the goal node.
- This avoids false conflicts when a robot has already reached the goal and others continue to move.

### PathAnalyzer
- Vertex conflict: two robots in the same node, same time.
- Edge conflict: two robots swap positions in a step.
- Returns a list of conflicts for each time-step.

### ConflictResolver
- Receives normalized paths and maps conflicts to time-frames.
- For each robot, decides whether to inject wait actions at conflict points using a policy (`_should_robot_wait`).
- `inject_strategic_waits` creates modified paths with node repetitions (wait).
- Also provides a fallback: `create_fallback_paths_with_waits` creates simple A* paths and adds staggered starts.

### PrioritizedPlanningMAPF
- Calculates dynamic priorities (distance, congestion, flexibility)
- Plans robots in order, adding paths to `reservations` (including future goal blocking)
- If conflicts remain, replans some robots selectively by removing previous reservations

### CBSPlanner
- Classic implementation of Conflict-Based Search: generates initial paths, finds the first conflict, generates child nodes by adding constraints and repeats until no conflicts or reaches limit

### MAPFPlanner
- Orchestrator:
  - executes the chosen strategy
  - applies the ConflictResolver (if enabled)
  - validates that paths start from the correct start, end at the correct goal and have no conflicts
  - in case of failure, tries fallback


## Core Mathematical Definitions

### Problem Definition
Let $G = (V, E)$ be a graph where $V$ is the set of vertices and $E$ is the set of edges.
- $n$ robots: $R = \{r_1, r_2, \ldots, r_n\}$
- Start positions: $S = \{s_1, s_2, \ldots, s_n\}$ where $s_i \in V$
- Goal positions: $G = \{g_1, g_2, \ldots, g_n\}$ where $g_i \in V$
- Path for robot $r_i$: $\pi_i = \langle v_{i,0}, v_{i,1}, \ldots, v_{i,T_i} \rangle$ where $v_{i,0} = s_i$ and $v_{i,T_i} = g_i$

### Conflict Types

#### Vertex Conflict
Two robots $r_i$ and $r_j$ have a vertex conflict at time $t$ if:
$$\exists t : v_{i,t} = v_{j,t} \text{ and } i \neq j$$

#### Edge Conflict
Two robots $r_i$ and $r_j$ have an edge conflict at time $t$ if:
$$v_{i,t-1} = v_{j,t} \text{ and } v_{i,t} = v_{j,t-1} \text{ and } v_{i,t-1} \neq v_{i,t}$$

## A* Algorithm

### Cost Function
For a node $v$ in the search:
$$f(v) = g(v) + h(v)$$

where:
- $g(v)$ = actual cost from start to $v$
- $h(v)$ = heuristic cost from $v$ to goal

### Euclidean Heuristic
$$h(v_a, v_b) = \sqrt{(x_a - x_b)^2 + (y_a - y_b)^2}$$

## Prioritized Planning

### Dynamic Priority Score
For robot $r_i$:
$$P_i = 0.5 \cdot d_i + 0.3 \cdot c_i - 0.2 \cdot f_i$$

where:
- $d_i$ = Euclidean distance from start to goal
- $c_i$ = congestion factor (number of nearby robots)
- $f_i$ = flexibility factor (number of adjacent edges at start)

### Congestion Factor
$$c_i = \sum_{j \neq i} \mathbb{I}[\min(||s_i - s_j||, ||g_i - g_j||) < \theta]$$

where $\mathbb{I}[\cdot]$ is the indicator function and $\theta$ is the proximity threshold.

### Reservation Table
$$R(v, t) = \begin{cases} 
1 & \text{if position } v \text{ is reserved at time } t \\
0 & \text{otherwise}
\end{cases}$$

### Goal Blocking Extension
For a path $\pi_i$ ending at goal $g_i$ at time $T_i$, reserve:
$$R(g_i, t) = 1 \quad \forall t \geq T_i$$

## Conflict-Based Search (CBS)

### CBS Node Structure
A CBS node $N$ contains:
- $N.constraints$: set of constraints $\{(type, robot, location, time)\}$
- $N.paths$: solution paths for all robots
- $N.cost = \sum_{i=1}^{n} |\pi_i|$: sum of path lengths

### Constraint Types
#### Vertex Constraint
$$(vertex, r_i, v, t) : \text{robot } r_i \text{ cannot be at vertex } v \text{ at time } t$$

#### Edge Constraint
$$(edge, r_i, (u,v), t) : \text{robot } r_i \text{ cannot traverse edge } (u,v) \text{ at time } t$$

### CBS Tree Expansion
Given conflict $C = (r_i, r_j, location, t)$:
1. Create child $N_1$ with constraint $(type, r_i, location, t)$
2. Create child $N_2$ with constraint $(type, r_j, location, t)$


## Validation Functions

### Path Validity
A solution $\Pi = \{\pi_1, \pi_2, \ldots, \pi_n\}$ is valid if:

1. **Start/Goal Constraints:**
   $$\forall i : \pi_i[0] = s_i \text{ and } \pi_i[T_i] = g_i$$

2. **Movement Constraints:**
   $$\forall i, t : (v_{i,t}, v_{i,t+1}) \in E \text{ or } v_{i,t} = v_{i,t+1}$$

3. **Conflict-Free:**
   $$\neg \exists i,j,t : i \neq j \text{ and } (v_{i,t} = v_{j,t} \text{ or edge conflict})$$

## Optimization Objectives

### Makespan Minimization
$$\min \max_i T_i$$

### Sum of Costs (SOC) Minimization
$$\min \sum_{i=1}^{n} T_i$$

### Conflict Minimization
$$\min \sum_{t=0}^{T_{max}} |conflicts(t)|$$

## Fallback Strategy

### Staggered Start Delays
For robot $r_i$ in sorted order, add initial delay:
$$delay_i = (i-1) \bmod w_{max}$$

The modified path becomes:
$$\pi_i^{fallback} = [s_i]^{delay_i} \oplus \pi_i^{base}$$

where $\pi_i^{base}$ is the basic A* path.

## Performance Metrics

### Solution Quality
- **Path Efficiency:** $\eta_i = \frac{optimal\_length_i}{|\pi_i|}$
- **Wait Ratio:** $\rho_i = \frac{wait\_actions_i}{|\pi_i|}$

### Algorithm Performance
- **Success Rate:** $SR = \frac{solved\_instances}{total\_instances}$
- **Planning Time:** $T_{plan}$ (seconds)
- **Nodes Expanded:** $N_{exp}$

### Conflict Resolution Effectiveness
$$effectiveness = \frac{conflicts_{before} - conflicts_{after}}{conflicts_{before}}$$