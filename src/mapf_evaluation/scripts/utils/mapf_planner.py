from abc import ABC, abstractmethod
import heapq
from collections import defaultdict
import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple, Set, Any
from enum import Enum
import copy

class ConflictType(Enum):
    VERTEX = "vertex"
    EDGE = "edge"


@dataclass
class Conflict:
    """Data class representing a conflict between robots"""
    conflict_type: ConflictType
    robots: List[str]
    location: Any  # Node ID for vertex, (from, to) tuple for edge
    time: int
    
    def __lt__(self, other):
        return self.time < other.time


class ConflictResolver:
    """Utility class for strategic conflict resolution with targeted wait actions"""
    
    def __init__(self, logger=None):
        self.logger = logger
        self.planner = BaseAStarPlanner(logger=logger)
    
    def inject_strategic_waits(self, paths: Dict[str, List[Tuple[int, int]]], max_wait_time: int = 3) -> Dict[str, List[Tuple[int, int]]]:
        """
        Inject strategic wait actions into paths at conflict points.
        
        Args:
        paths (Dict[str, List[Tuple[int, int]]]): Dictionary of robot names to paths.
        max_wait_time (int): Maximum wait time in seconds.
        
        Returns:
        Dict[str, List[Tuple[int, int]]]: Modified paths with wait actions.
        """
        if not paths:
            return paths
        
        # Prima normalizza i path per gestione corretta dei goal
        max_length = max(len(path) for path in paths.values())
        normalized_paths = {}
        
        for robot, path in paths.items():
            if len(path) < max_length:
                goal_node = path[-1]
                extended_path = path + [goal_node] * (max_length - len(path))
                normalized_paths[robot] = extended_path
            else:
                normalized_paths[robot] = path

        conflicts = PathAnalyzer.find_all_conflicts(normalized_paths)
        if not conflicts:
            return paths 
        
        self._log_info(f"Found {len(conflicts)} conflicts, injecting strategic waits")
        
        
        conflict_map = self._build_conflict_map(conflicts)
        
      
        modified_paths = {}
        for robot, original_path in paths.items():
            modified_paths[robot] = self._add_strategic_waits_to_path(
                robot, original_path, conflict_map, max_wait_time
            )
        
        return modified_paths
    
    def _build_conflict_map(self, conflicts: List[Conflict]) -> Dict[int, List[Conflict]]:
        """
        Build a map of conflicts organized by time
        
        Args:
            conflicts (List[Conflict]): List of conflicts to organize objects
        
        Returns:
            Dict[int, List[Conflict]]: Conflict map organized by time
        """
        conflict_map: Dict[int, List[Conflict]] = defaultdict(list)
        for conflict in conflicts:
            conflict_map[conflict.time].append(conflict)
        return dict(conflict_map)
    
    def _add_strategic_waits_to_path(
        self, 
        robot: str, 
        path: List[Tuple[int, int]], 
        conflict_map: Dict[int, List[Conflict]], 
        max_wait_time: int
    ) -> List[Tuple[int, int]]:
        """
        Add strategic wait actions into a path at conflict points.
        
        Args:
            robot (str): Robot name
            path (List[Tuple[int, int]]): Original path
            conflict_map (Dict[int, List[Conflict]]): Conflict map organized by time
            max_wait_time (int): Maximum wait time in seconds
        
        Returns:
            List[Tuple[int, int]]: Modified path with wait actions
        """
        if not path:
            return path
        
        new_path = []
        time_offset = 0  # Track how much we've delayed this robot
        
        for original_time, node in enumerate(path):
            current_time = original_time + time_offset
            
            # Check if this robot has conflicts at this time/location
            robot_conflicts = self._get_robot_conflicts_at_time(
                robot, current_time, node, conflict_map
            )
            
            if robot_conflicts:
                # Decide if this robot should wait based on priority
                should_wait = self._should_robot_wait(robot, robot_conflicts)
                
                if should_wait:
                    wait_duration = min(len(robot_conflicts), max_wait_time)
                    self._log_info(f"Adding {wait_duration} wait steps for {robot} at node {node} (time {current_time})")
                    
                    # Add wait actions
                    prev_node = new_path[-1] if new_path else node
                    for _ in range(wait_duration):
                        new_path.append(prev_node)
                    
                    time_offset += wait_duration
            
            new_path.append(node)
        
        return new_path
    
    def _get_robot_conflicts_at_time(
        self, 
        robot: str, 
        time: int, 
        node: Any, 
        conflict_map: Dict[int, List[Conflict]]
    ) -> List[Conflict]:
        """
        Get conflicts involving this robot at this time/location
        
        Args:
            robot (str): Robot name
            time (int): Time to check for conflicts
            node (Any): Node to check for conflicts
            conflict_map (Dict[int, List[Conflict]]): Conflict map organized by time
        
        Returns:
            List[Conflict]: Conflicts involving this robot at this time/location
        """
        robot_conflicts = []
        
        # Check conflicts at this exact time
        for t in range(max(0, time-1), time+2):  # Check time window
            if t in conflict_map:
                for conflict in conflict_map[t]:
                    if (robot in conflict.robots and 
                        (conflict.location == node or 
                         (isinstance(conflict.location, tuple) and node in conflict.location))):
                        robot_conflicts.append(conflict)
        
        return robot_conflicts
    
    def _should_robot_wait(self, robot: str, conflicts: List[Conflict]) -> bool:
        """
        Decide if this robot should wait based on the number of conflicts it is involved in
        In this implementation, robots involved in more conflicts wait
        """
        conflict_counts = {r: 0 for r in set().union(*[c.robots for c in conflicts])}
        for conflict in conflicts:
            for r in conflict.robots:
                conflict_counts[r] += 1
        
        max_conflict_count = max(conflict_counts.values())
        if conflict_counts[robot] == max_conflict_count:
            return True
        return False
    
    
    def create_fallback_paths_with_waits(
        self, 
        starts: Dict[str, Tuple[int, int]], 
        goals: Dict[str, Tuple[int, int]], 
        graph: Dict[int, List[int]], 
        max_wait_per_robot: int = 10) -> Optional[Dict[str, List[Tuple[int, int]]]]:
        """
        Create fallback paths with staggered starts for all robots
        
        Args:
            starts (Dict[str, Tuple[int, int]]): Robot start positions
            goals (Dict[str, Tuple[int, int]]): Robot goal positions
            graph (Dict[int, List[int]]): Graph to plan on
            max_wait_per_robot (int): Maximum wait time for each robot
        
        Returns:
            Optional[Dict[str, List[Tuple[int, int]]]]: Fallback paths with wait actions
        """
        self._log_info("Creating fallback paths with staggered starts")
        
        fallback_paths = {}
        
        # Sort robots for consistent ordering
        sorted_robots = sorted(starts.keys())
        
        for i, robot in enumerate(sorted_robots):
            # Calculate simple A* path
            # path = self._simple_astar(starts[robot], goals[robot], graph)
            path = self.planner._plan_single_robot(starts[robot], goals[robot], graph)
            if not path:
                self._log_info(f"Could not find fallback path for robot {robot}")
                return None
            
            # Add initial wait based on robot index
            wait_time = i % max_wait_per_robot
            if wait_time > 0:
                # Add wait actions at start
                path_with_wait = [starts[robot]] * wait_time + path
                fallback_paths[robot] = path_with_wait
                self._log_info(f"Robot {robot} fallback path with {wait_time} initial wait steps")
            else:
                fallback_paths[robot] = path
        
        return fallback_paths
    
    
    def _log_info(self, message: str):
        if self.logger:
            self.logger.info(f"|CONFLICT_RESOLVER| {message}")

    
    def _log_info(self, message: str):
        if self.logger:
            self.logger.info(f"|CONFLICT_RESOLVER| {message}")



@dataclass
class PlanningResult:
    """Container for planning results and metadata"""
    paths: Optional[Dict[str, List]]
    success: bool
    planning_time: float
    nodes_expanded: int
    conflicts_resolved: int = 0
    replanning_episodes: int = 0
    algorithm_metadata: Dict[str, Any] = None


class PathAnalyzer:
    """
    Utility class for path analysis, wait count, conflict detection (vertex/edge)
    """
    
    @staticmethod
    def count_wait_actions(path: List) -> int:
        """Count wait actions in a path"""
        return sum(1 for i in range(1, len(path)) if path[i] == path[i-1])
    
    @staticmethod
    def calculate_direct_distance(start_node, goal_node, graph) -> float:
        """Calculate Euclidean distance between nodes"""
        start = graph[start_node]
        goal = graph[goal_node]
        return math.hypot(start.x - goal.x, start.y - goal.y)
    
    @staticmethod
    def find_all_conflicts(paths: Dict[str, List]) -> List[Conflict]:
        """
        Find all conflicts between paths with proper goal blocking
        
        Returns a list of Conflict objects
        """
        if not paths:
            return []
        
        conflicts = []
        
        # Normalizzati i path alla stessa lunghezza mantenendo i robot ai goal
        max_length = max(len(path) for path in paths.values())
        normalized_paths = {}
        
        for robot, path in paths.items():
            if len(path) < max_length:
                # Estendi il path mantenendo il robot al goal
                goal_node = path[-1]
                extended_path = path + [goal_node] * (max_length - len(path))
                normalized_paths[robot] = extended_path
            else:
                normalized_paths[robot] = path
        
        for t in range(max_length):
            # Vertex conflicts
            positions = {}
            for robot, path in normalized_paths.items():
                pos = path[t]
                if pos in positions:
                    conflicts.append(Conflict(
                        ConflictType.VERTEX, [robot, positions[pos]], pos, t
                    ))
                positions[pos] = robot
            
            # Edge conflicts (swapping)
            if t > 0:
                for robot1, path1 in normalized_paths.items():
                    for robot2, path2 in normalized_paths.items():
                        if robot1 >= robot2:
                            continue
                        
                        pos1_t = path1[t]
                        pos1_prev = path1[t-1]
                        pos2_t = path2[t]
                        pos2_prev = path2[t-1]
                        
                        if (pos1_t == pos2_prev and pos2_t == pos1_prev and 
                            pos1_t != pos2_t):
                            conflicts.append(Conflict(
                                ConflictType.EDGE, [robot1, robot2], 
                                (pos1_prev, pos1_t), t
                            ))
        
        return conflicts


class BaseAStarSolver:
    """Base A* solver with common functionality"""
    
    def __init__(self, logger=None):
        self.logger = logger
        self.nodes_expanded = 0
    
    def heuristic(self, a, b, graph) -> float:
        """Euclidean distance heuristic"""
        node_a, node_b = graph[a], graph[b]
        return math.hypot(node_a.x - node_b.x, node_a.y - node_b.y)
    
    def get_neighbors(self, current, graph, include_wait=True) -> List:
        """Get neighbors including optional wait action"""
        neighbors = [edge[0] for edge in graph[current].edges]
        if include_wait:
            neighbors.append(current)  # Wait action
        return neighbors
    
    def violates_constraints(self, node, time, constraints) -> bool:
        """Check if node at time violates any constraints"""
        for constraint in constraints:
            if self._matches_constraint(node, time, constraint):
                return True
        return False
    
    def _matches_constraint(self, node, time, constraint) -> bool:
        """Check if a specific constraint is violated"""
        if len(constraint) == 3 and constraint[0] == 'vertex':
            _, forbidden_node, forbidden_time = constraint
            return node == forbidden_node and time == forbidden_time
        elif len(constraint) == 4 and constraint[0] == 'edge':
            # Handle edge constraints if needed
            pass
        return False


class MAPFAlgorithm(ABC):
    """Abstract base class for MAPF algorithms"""
    
    def __init__(self, max_planning_time=10.0, logger=None):
        self.max_planning_time = max_planning_time
        self.logger = logger
        self.nodes_expanded = 0
        self.planning_time = 0
    
    @abstractmethod
    def plan_paths(self, starts: Dict[str, Any], goals: Dict[str, Any], 
                  graph, constraints: Dict = None, reservations=None) -> PlanningResult:
        """Plan paths for multiple agents"""
        pass
    
    def _log_info(self, message: str, algorithm_prefix: str = "MAPF"):
        """Centralized logging"""
        if self.logger:
            self.logger.info(f"|{algorithm_prefix}| {message}")
    
    def _log_debug(self, message: str, algorithm_prefix: str = "MAPF"):
        """Centralized debug logging"""
        if self.logger:
            self.logger.debug(f"|{algorithm_prefix}| {message}")
    
    def _log_error(self, message: str, algorithm_prefix: str = "MAPF"):
        """Centralized error logging"""
        if self.logger:
            self.logger.error(f"|{algorithm_prefix}| {message}")


class BaseAStarPlanner(MAPFAlgorithm):
    """A* baseline without conflict resolution"""
    
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.solver = BaseAStarSolver(self.logger)
        self._log_info("Initializing Base A* planner (no conflict resolution)", "BASE_ASTAR")
    
    def plan_paths(self, starts, goals, graph, constraints=None, reservations=None) -> PlanningResult:
        start_time = time.time()
        paths = {}
        self.nodes_expanded = 0
        
        self._log_info(f"Planning paths for {len(starts)} robots", "BASE_ASTAR")
        
        for robot in starts:
            path = self._plan_single_robot(starts[robot], goals[robot], graph)
            if path:
                paths[robot] = path
                self._log_info(f"Robot {robot} path: {path} (length: {len(path)})", "BASE_ASTAR")
            else:
                self._log_error(f"No path found for robot {robot}", "BASE_ASTAR")
        
        planning_time = time.time() - start_time
        conflicts = PathAnalyzer.find_all_conflicts(paths) if paths else []
        
        self._log_info(f"Planning completed in {planning_time:.3f}s with {len(conflicts)} potential conflicts", "BASE_ASTAR")
        
        return PlanningResult(
            paths=paths if paths else None,
            success=bool(paths),
            planning_time=planning_time,
            nodes_expanded=self.nodes_expanded
        )
    
    def _plan_single_robot(self, start, goal, graph):
        """Simple A* for single robot"""
        open_set = [(0, start, [])]
        closed_set = set()
        
        while open_set:
            f_score, current, path = heapq.heappop(open_set)
            self.nodes_expanded += 1
            
            if current == goal:
                return path + [current]
            
            if current in closed_set:
                continue
            closed_set.add(current)
            
            for neighbor in self.solver.get_neighbors(current, graph, False):
                if neighbor not in closed_set:
                    new_path = path + [current]
                    g_score = len(new_path)
                    h_score = self.solver.heuristic(neighbor, goal, graph)
                    heapq.heappush(open_set, (g_score + h_score, neighbor, new_path))
        
        return None


class PrioritizedPlanningMAPF(MAPFAlgorithm):
    """Prioritized Planning with conflict resolution"""
    
    def __init__(self, max_replanning_attempts=5, **kwargs):
        super().__init__(**kwargs)
        self.max_replanning_attempts = max_replanning_attempts
        self.solver = BaseAStarSolver(self.logger)
        self.replanning_episodes = 0
        
    def plan_paths(self, starts, goals, graph, constraints=None, reservations=None) -> PlanningResult:
        start_time = time.time()
        paths = {}
        dynamic_reservations = set() 
        self.nodes_expanded = 0
        self.replanning_episodes = 0
        
        constraints = constraints or {}
        
        self._log_info(f"Starting Prioritized Planning for {len(starts)} robots", "PP")
        
        # Calculate priorities and plan initial paths
        robot_priorities = self._calculate_dynamic_priorities(starts, goals, graph)
        
        for robot in robot_priorities:
            if time.time() - start_time > self.max_planning_time:
                break
            
            path = self._plan_single_robot_with_reservations(
                robot, starts[robot], goals[robot], graph,
                dynamic_reservations, constraints.get(robot, [])
            )
            
            if path:
                paths[robot] = path
                self._add_to_reservations(path, dynamic_reservations)
                self._log_info(f"Robot {robot} initial path: {path}", "PP")
            else:
                self._log_error(f"Failed to find initial path for robot {robot}", "PP")
                return PlanningResult(paths if paths else {}, False, time.time() - start_time, self.nodes_expanded)
        
        # Resolve conflicts
        conflicts_resolved = self._resolve_conflicts(
            paths, starts, goals, graph, dynamic_reservations, start_time
        )
        
        planning_time = time.time() - start_time
        
        self._log_info(f"Completed in {planning_time:.3f}s, conflicts resolved: {conflicts_resolved}, replanning episodes: {self.replanning_episodes}", "PP")
        
        return PlanningResult(
            paths=paths,
            success=True,
            planning_time=planning_time,
            nodes_expanded=self.nodes_expanded,
            conflicts_resolved=conflicts_resolved,
            replanning_episodes=self.replanning_episodes
        )
    
    def _calculate_dynamic_priorities(self, starts, goals, graph):
        """Calculate robot priorities based on multiple factors"""
        priority_scores = []
        
        for robot in starts:
            start_node = graph[starts[robot]]
            goal_node = graph[goals[robot]]
            
            distance = math.hypot(start_node.x - goal_node.x, start_node.y - goal_node.y)
            congestion = self._estimate_congestion(robot, starts, goals, graph)
            flexibility = len(graph[starts[robot]].edges)
            
            score = distance * 0.5 + congestion * 0.3 - flexibility * 0.2
            priority_scores.append((score, robot))
        
        priority_scores.sort(reverse=True)
        return [robot for _, robot in priority_scores]
    
    def _estimate_congestion(self, robot, starts, goals, graph):
        """Estimate congestion for priority calculation"""
        congestion = 0
        robot_start = graph[starts[robot]]
        robot_goal = graph[goals[robot]]
        
        for other_robot in starts:
            if other_robot == robot:
                continue
            
            other_start = graph[starts[other_robot]]
            other_goal = graph[goals[other_robot]]
            
            start_distance = math.hypot(robot_start.x - other_start.x, 
                                     robot_start.y - other_start.y)
            goal_distance = math.hypot(robot_goal.x - other_goal.x,
                                     robot_goal.y - other_goal.y)
            
            if start_distance < 10.0 or goal_distance < 10.0:
                congestion += 1
        
        return congestion
    
    def _plan_single_robot_with_reservations(self, robot, start, goal, graph, reservations, constraints):
        """Plan path considering reservations and constraints"""
        open_set = [(0, start, [], 0)]
        closed_set = set()
        
        while open_set:
            f_score, current, path, current_time = heapq.heappop(open_set)
            self.nodes_expanded += 1
            
            if current == goal:
                return path + [current]
            
            if (current, current_time) in closed_set:
                continue
            closed_set.add((current, current_time))
            
            for neighbor in self.solver.get_neighbors(current, graph):
                new_path = path + [current]
                new_time = current_time + 1
                
                # Check reservations and constraints
                if (neighbor, new_time) in reservations:
                    continue
                if self.solver.violates_constraints(neighbor, new_time, constraints):
                    continue
                
                g = new_time
                h = self.solver.heuristic(neighbor, goal, graph)
                heapq.heappush(open_set, (g + h, neighbor, new_path, new_time))
        
        return None
    
    def _add_to_reservations(self, path, reservations):
        """Add path to reservation table with goal blocking"""
        goal_node = path[-1]
        
        for t, node in enumerate(path):
            reservations.add((node, t))
            # Buffer temporali
            if t > 0:
                reservations.add((node, t-1))
            reservations.add((node, t+1))
        
        # Prenota il goal per tutti i tempi futuri (simulazione infinita)
        # Prenotiamo per un orizzonte temporale ragionevole
        MAX_TIME_HORIZON = len(path) + 50  # Orizzonte esteso
        for future_t in range(len(path), MAX_TIME_HORIZON):
            reservations.add((goal_node, future_t))
        
    def _resolve_conflicts(self, paths, starts, goals, graph, reservations, start_time):
        """Resolve conflicts through selective replanning"""
        conflicts_resolved = 0
        
        for attempt in range(self.max_replanning_attempts):
            if time.time() - start_time > self.max_planning_time:
                break
            
            conflicts = PathAnalyzer.find_all_conflicts(paths)
            if not conflicts:
                break
            
            conflicts_resolved += len(conflicts)
            self.replanning_episodes += 1
            
            # Handle top conflicts
            for conflict in conflicts[:3]:
                replan_robot = min(conflict.robots, key=lambda r: len(paths[r]))
                
                self._log_info(f"Replanning for robot {replan_robot} due to conflict", "PP")
                
                # Remove old reservations and replan
                self._remove_from_reservations(paths[replan_robot], reservations)
                
                new_path = self._plan_single_robot_with_reservations(
                    replan_robot, starts[replan_robot], goals[replan_robot],
                    graph, reservations, []
                )
                
                if new_path:
                    paths[replan_robot] = new_path
                    self._add_to_reservations(new_path, reservations)
        
        return conflicts_resolved
    
    def _remove_from_reservations(self, path, reservations):
        """Remove path from reservations including goal blocking"""
        goal_node = path[-1]
        
        for t, node in enumerate(path):
            reservations.discard((node, t))
            reservations.discard((node, t-1))
            reservations.discard((node, t+1))
        
        # NUOVO: Rimuovi anche le prenotazioni future del goal
        MAX_TIME_HORIZON = len(path) + 50
        for future_t in range(len(path), MAX_TIME_HORIZON):
            reservations.discard((goal_node, future_t))


class SIPPPlanner:
    
    @dataclass
    class SIPPNode:
        position: Tuple[int, int]
        g_cost: float # Cost from start
        h_cost: float # Heuristic cost to goal
        f_cost: float # g + h
        time: int
        safe_interval: Tuple[int, int] # (start_time, end_time)
        parent: Optional['SIPPPlanner.SIPPNode']

        def __lt__(self, other):
            # Comparison for the priority queue
            return self.f_cost < other.f_cost or (
                self.f_cost == other.f_cost and self.g_cost < other.g_cost
            )
    def __init__(self, logger=None):
        self.logger = logger
        # The low-level planner now requires the full graph and all constraints.

    def plan(self, start_pos, goal_pos, graph, constraints: Dict[str, Any]):
        
        # A* priority queue
        open_set = []
        # Dictionary to track visited states to avoid cycles and redundant work.
        visited = {} # Stores (position, time) to SIPPNode

        # Create a dictionary to quickly look up constraints
        # Key: (node_id, time), Value: 'vertex' or 'edge'
        constraint_map = defaultdict(lambda: 'none')
        for cons_type, loc, time in constraints:
            if cons_type == 'vertex':
                constraint_map[(loc, time)] = 'vertex'
            elif cons_type == 'edge':
                from_node, to_node = loc
                constraint_map[(from_node, to_node, time)] = 'edge'

        # Initial node
        h_start = self.heuristic(start_pos, goal_pos)
        start_node = self.SIPPNode(
            position=start_pos,
            g_cost=0,
            h_cost=h_start,
            f_cost=h_start,
            time=0,
            safe_interval=(0, float('inf')), # Initially, the entire timeline is safe.
            parent=None
        )

        heapq.heappush(open_set, start_node)
        visited[(start_pos, 0)] = start_node # Store by (position, time)

        while open_set:
            current_node = heapq.heappop(open_set)

            # Check for goal achievement.
            if current_node.position == goal_pos:
                return self._reconstruct_path(current_node)

            # Generate successors
            neighbors = graph.get_neighbors(current_node.position)
            for neighbor in neighbors:
                
                # Check for conflicts on the path to the neighbor
                next_time = current_node.time + 1
                from_node = current_node.position
                to_node = neighbor

                # Vertex conflict check
                if constraint_map[(to_node, next_time)] == 'vertex':
                    continue
                
                # Edge conflict check
                if constraint_map[(from_node, to_node, next_time)] == 'edge':
                    continue

                # Calculate new g_cost and h_cost
                new_g_cost = current_node.g_cost + 1
                new_h_cost = self.heuristic(neighbor, goal_pos)
                new_f_cost = new_g_cost + new_h_cost

                # Create the successor node
                successor = self.SIPPNode(
                    position=neighbor,
                    g_cost=new_g_cost,
                    h_cost=new_h_cost,
                    f_cost=new_f_cost,
                    time=next_time,
                    safe_interval=(0, float('inf')),
                    parent=current_node
                )
                
                # Check if we have a better path to this node
                if (neighbor, next_time) not in visited or new_f_cost < visited[(neighbor, next_time)].f_cost:
                    visited[(neighbor, next_time)] = successor
                    heapq.heappush(open_set, successor)
        
        return None # No path found

    def _reconstruct_path(self, node):
        path = []
        while node:
            path.append(node.position)
            node = node.parent
        return path[::-1] # Reverse the path

    def heuristic(self, a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

class CBSPlanner(MAPFAlgorithm):
    """Conflict-Based Search (CBS) with proper conflict resolution"""
    
    @dataclass
    class CBSNode:
        """Node in CBS search tree"""
        constraints: Dict[str, List]
        paths: Dict[str, List]
        cost: int
        
        def __lt__(self, other):
            return self.cost < other.cost
    
    def __init__(self, max_nodes=1000, **kwargs):
        
        super().__init__(**kwargs)
        self.max_nodes = max_nodes
        self.solver = BaseAStarSolver(self.logger)
        self.conflicts_found = 0
        self.constraints_added = 0
        
    def plan_paths(self, starts: Dict[str, Any], goals: Dict[str, Any], 
                  graph, constraints: Dict = None, reservations=None) -> PlanningResult:
        """Plan paths using CBS with proper conflict resolution"""
        start_time = time.time()
        self.nodes_expanded = 0
        self.conflicts_found = 0
        self.constraints_added = 0
        
        self._log_info(f"Starting CBS planning for {len(starts)} robots", "CBS")
        
        # Generate initial paths (senza constraints)
        initial_paths = self._generate_initial_paths(starts, goals, graph)
        
        self._log_info(f"Initial paths generated: {initial_paths}", "CBS")
        if not initial_paths:
            self._log_error("Failed to generate initial paths", "CBS")
            return PlanningResult(None, False, time.time() - start_time, self.nodes_expanded)
        
        self._log_info(f"Initial paths: {initial_paths}", "CBS")
        
        # Initialize CBS tree
        root = self.CBSNode(
            constraints={robot: [] for robot in starts.keys()},  # FIX: Inizializza constraints per tutti i robot
            paths=initial_paths,
            cost=sum(len(path) for path in initial_paths.values())
        )
        
        open_set = [root]
        
        # CBS main loop
        while open_set and self.nodes_expanded < self.max_nodes:
            if time.time() - start_time > self.max_planning_time:
                self._log_error("Planning time exceeded", "CBS")
                break
            
            current_node = heapq.heappop(open_set)
            self.nodes_expanded += 1
            
            # self._log_info(f"Expanding node with cost {current_node.cost}", "CBS")
            
            conflicts = PathAnalyzer.find_all_conflicts(current_node.paths)
            # self._log_info(f"Found {len(conflicts)} conflicts", "CBS")  
            # self._log_info(f"Conflicts: {conflicts}", "CBS")

            if not conflicts or self.nodes_expanded >= self.max_nodes:
                # Solution found!
                planning_time = time.time() - start_time
                self._log_info(f"Solution found! Time: {planning_time:.3f}s, nodes: {self.nodes_expanded}", "CBS")
                
                return PlanningResult(
                    paths=current_node.paths,
                    success=True,
                    planning_time=planning_time,
                    nodes_expanded=self.nodes_expanded,
                    conflicts_resolved=self.conflicts_found,
                    algorithm_metadata={'constraints_added': self.constraints_added}
                )
            
            # Prendi il primo conflitto per branching
            conflict = conflicts[0]
            self.conflicts_found += 1
            
            # self._log_info(f"Conflict found: {conflict.conflict_type.value} between {conflict.robots} at {conflict.location} time {conflict.time}", "CBS")
            
            # Generate child nodes con constraints corretti
            child_nodes = self._generate_child_nodes(current_node, conflict, starts, goals, graph)
            
            for child in child_nodes:
                if child is not None:
                    heapq.heappush(open_set, child)
        
        planning_time = time.time() - start_time
        self._log_error(f"CBS failed - no solution found in {planning_time:.3f}s", "CBS")
        
        return PlanningResult(None, False, planning_time, self.nodes_expanded)
    
    def _generate_initial_paths(self, starts, goals, graph):
        """Generate initial paths usando A* semplice senza constraints"""
        initial_paths = {}
        
        for robot in starts:
            # path = self._simple_astar(starts[robot], goals[robot], graph)
            path = self._plan_single_robot_with_cbs_constraints(
                robot, starts[robot], goals[robot], graph, []
            )
            self._log_info(f"Initial path for {robot}: {path}", "CBS")
            if path is None:
                self._log_error(f"No initial path found for robot {robot}", "CBS")
                return None
            initial_paths[robot] = path
            self._log_info(f"Initial path for {robot}: {path}", "CBS")
            
        return initial_paths
    
   
    def _plan_single_robot_with_cbs_constraints(self, robot, start, goal, graph, constraints):
        """Plan path for single robot with CBS constraints (include wait actions)"""
        # A* with time-based state
        # State: (node, time)
        
        open_set = [(0, self.solver.heuristic(start, goal, graph), start, [], 0)]  # (f_score, h_score, current, path, time)
        closed_set = set()
        
        while open_set:
            _, _, current, path, current_time = heapq.heappop(open_set)
            
            state = (current, current_time)
            
            if state in closed_set:
                continue
            closed_set.add(state)
            
            if current == goal:
                return path + [current]
            
            # Check if this state violates any constraints
            # This is an extra check for safety, though the transition check is key
            if self._violates_cbs_constraints(None, current, current_time, constraints):
                continue
            
            neighbors = list(self.solver.get_neighbors(current, graph, include_wait=False))
            
            for neighbor in neighbors:
                new_path = path + [current]
                new_time = current_time + 1
                
                # Check for vertex constraints on the new state
                if self._violates_cbs_constraints(current, neighbor, new_time, constraints):
                    continue
                    
                new_state = (neighbor, new_time)
                if new_state in closed_set:
                    continue
                
                g = new_time
                h = self.solver.heuristic(neighbor, goal, graph)
                
                heapq.heappush(open_set, (g + h, h, neighbor, new_path, new_time))
        
        return None
    
    def _generate_child_nodes(self, parent_node, conflict, starts, goals, graph):
        child_nodes = []

        if conflict.conflict_type == ConflictType.VERTEX:
            # Per i conflitti VERTEX, crea un ramo per ogni robot
            for robot in conflict.robots:
                new_constraints = copy.deepcopy(parent_node.constraints)
                constraint = ('vertex', conflict.location, conflict.time)
                new_constraints[robot].append(constraint)
                self.constraints_added += 1

                new_path = self._plan_single_robot_with_cbs_constraints(
                    robot, starts[robot], goals[robot], graph, new_constraints[robot]
                )

                if new_path is not None:
                    new_paths = copy.deepcopy(parent_node.paths)
                    new_paths[robot] = new_path
                    child = self.CBSNode(
                        constraints=new_constraints,
                        paths=new_paths,
                        cost=sum(len(path) for path in new_paths.values())
                    )
                    child_nodes.append(child)
        
        elif conflict.conflict_type == ConflictType.EDGE:
            robot1, robot2 = conflict.robots
            from_node, to_node = conflict.location
            time = conflict.time

            # Ramo 1: Vincolo per il robot1 sull'arco (from_node, to_node)
            new_constraints1 = copy.deepcopy(parent_node.constraints)
            new_constraints1[robot1].append(('edge', from_node, to_node, time))
            self.constraints_added += 1
            new_path1 = self._plan_single_robot_with_cbs_constraints(
                robot1, starts[robot1], goals[robot1], graph, new_constraints1[robot1]
            )

            if new_path1 is not None:
                new_paths1 = copy.deepcopy(parent_node.paths)
                new_paths1[robot1] = new_path1
                child1 = self.CBSNode(
                    constraints=new_constraints1,
                    paths=new_paths1,
                    cost=sum(len(path) for path in new_paths1.values())
                )
                child_nodes.append(child1)
            
            # Ramo 2: Vincolo per il robot2 sull'arco inverso (to_node, from_node)
            new_constraints2 = copy.deepcopy(parent_node.constraints)
            new_constraints2[robot2].append(('edge', to_node, from_node, time))
            self.constraints_added += 1
            new_path2 = self._plan_single_robot_with_cbs_constraints(
                robot2, starts[robot2], goals[robot2], graph, new_constraints2[robot2]
            )

            if new_path2 is not None:
                new_paths2 = copy.deepcopy(parent_node.paths)
                new_paths2[robot2] = new_path2
                child2 = self.CBSNode(
                    constraints=new_constraints2,
                    paths=new_paths2,
                    cost=sum(len(path) for path in new_paths2.values())
                )
                child_nodes.append(child2)
        
        return child_nodes
    
    def _create_constraint_from_conflict(self, conflict: Conflict, robot: str):
        """Create CBS constraint from conflict object"""
        if conflict.conflict_type == ConflictType.VERTEX:
            return ('vertex', conflict.location, conflict.time)
        else:  # EDGE conflict
            from_node, to_node = conflict.location
            return ('edge', from_node, to_node, conflict.time)
    
    def _violates_cbs_constraints(self, from_node, to_node, time, constraints):
        """Check if a movement violates CBS constraints"""
        for constraint in constraints:
            if constraint[0] == 'vertex':
                # Vertex constraint: (type, node, time)
                _, forbidden_node, forbidden_time = constraint
                # A vertex constraint applies to the arrival node at a specific time.
                if to_node == forbidden_node and time == forbidden_time:
                    return True
            elif constraint[0] == 'edge':
                # Edge constraint: (type, from_node, to_node, time)
                _, forbidden_from, forbidden_to, forbidden_time = constraint
                # An edge constraint applies to a specific transition at a specific time.
                if (from_node == forbidden_from and 
                    to_node == forbidden_to and 
                    time == forbidden_time):
                    return True
        return False


class MAPFPlanner:
    """Main MAPF planner with algorithm selection and comprehensive analysis"""
    
    def __init__(self, graph, algorithm='pp', logger=None,enable_conflict_resolution=True, **algorithm_params):
        self.graph = graph
        self.logger = logger
        self.algorithm_name = algorithm
        self.enable_conflict_resolution = enable_conflict_resolution
        
        if self.logger: 
            self.logger.info(f"|MAPF_PLANNER| Initializing with algorithm: {algorithm}")
        
        if algorithm == 'astar':
            self.strategy = BaseAStarPlanner(logger=logger, **algorithm_params)
        elif algorithm == 'pp':
            self.strategy = PrioritizedPlanningMAPF(logger=logger, **algorithm_params)
        elif algorithm == 'cbs':
            self.strategy = CBSPlanner(logger=logger, **algorithm_params)
        else:
            raise ValueError(f"Unknown algorithm: {algorithm}, possible algorithms are: 'astar', 'pp', 'cbs'")
        
        if enable_conflict_resolution:
            self.conflict_resolver = ConflictResolver(logger)
        else:
            self.conflict_resolver = None
        
        if self.logger:
            conflict_status = "with conflict resolution" if enable_conflict_resolution else "without conflict resolution"
            self.logger.info(f"|ENHANCED_MAPF_PLANNER| Initialized {algorithm} {conflict_status}")
        
    def validate_path_solution(self, paths: Dict[str, List], starts: Dict[str, Any], goals: Dict[str, Any]) -> bool:
        """Valida che tutti i path siano validi e raggiungano i goal"""
        if not paths:
            return False
        
        for robot in starts:
            if robot not in paths:
                return False
            
            path = paths[robot]
            if not path:
                return False
            
            # Verifica start e goal
            if path[0] != starts[robot]:
                return False
            if path[-1] != goals[robot]:
                return False
        
        # Verifica conflitti finali
        conflicts = PathAnalyzer.find_all_conflicts(paths)
        return len(conflicts) == 0
        # return True



    def plan_paths(
        self, 
        starts: Dict[str, Any], 
        goals: Dict[str, Any], 
        scenario_info: Optional[Dict] = None
    ) -> Optional[Dict[str, List]]:
        """
        Main MAPF planner with algorithm selection and comprehensive analysis
        
        Args:
            starts (Dict[str, Any]): Robot start positions
            goals (Dict[str, Any]): Robot goal positions
            scenario_info (Optional[Dict], optional): Scenario information. Defaults to None.
        
        Returns:
            Optional[Dict[str, List]]: Final paths after conflict resolution and fallback strategies
        """

        if not self._validate_input(starts, goals):
            return None
        
        try:
            # STEP 1: Run original algorithm
            self._log_info(f"Running original {self.algorithm_name} algorithm")
            result: PlanningResult = self.strategy.plan_paths(starts, goals, self.graph)
            
            if result and result.success and result.paths and len(result.paths) == len(starts):
                # STEP 2: Apply conflict resolution
                final_paths: Dict[str, List] = result.paths
                
                if self.conflict_resolver:
                    conflicts_before: List[Conflict] = PathAnalyzer.find_all_conflicts(result.paths)
                    if conflicts_before:
                        self._log_info(f"Applying conflict resolution to {len(conflicts_before)} conflicts")
                        final_paths: Dict[str, List] = self.conflict_resolver.inject_strategic_waits(result.paths)
                        
                        conflicts_after: List[Conflict] = PathAnalyzer.find_all_conflicts(final_paths)
                        self._log_info(f"Conflicts reduced: {len(conflicts_before)} → {len(conflicts_after)}")
                        self._log_info(f"Final paths after conflict resolution: {final_paths}")
                        self._log_info(f"Conflicts after resolution: {conflicts_after}")
                
                if self.validate_path_solution(final_paths, starts, goals):
                    return final_paths
                else:
                    self._log_info("Final validation failed, trying fallback")
            
            # STEP 3: Fallback strategies
            self._log_info("Primary algorithm failed or incomplete, trying fallback strategies")
            
            if self.conflict_resolver:
                fallback_paths: Dict[str, List] = self.conflict_resolver.create_fallback_paths_with_waits(
                    starts, goals, self.graph
                )
                
                if fallback_paths and self.validate_path_solution(fallback_paths, starts, goals):
                    self._log_info("Fallback strategy successful")
                    final_fallback: Dict[str, List] = self.conflict_resolver.inject_strategic_waits(fallback_paths)
                    return final_fallback
            
            self._log_info("All strategies failed")
            return None
            
        except Exception as e:
            self._log_error(f"Planning failed with exception: {str(e)}")
            return None
    def _validate_input(self, starts, goals):
        """Validate input parameters"""
        if len(starts) != len(goals):
            self._log_error(f"Mismatch: {len(starts)} starts vs {len(goals)} goals")
            return False
        
        for robot in starts:
            if robot not in goals:
                self._log_error(f"Robot {robot} has start but no goal")
                return False
            
            if starts[robot] not in self.graph or goals[robot] not in self.graph:
                self._log_error(f"Invalid nodes for robot {robot}")
                return False
        
        return True
    
    def _log_info(self, message):
        if self.logger:
            self.logger.info(f"|MAPF_PLANNER| {message}")
    
    def _log_error(self, message):
        if self.logger:
            self.logger.error(f"|MAPF_PLANNER| {message}")
    