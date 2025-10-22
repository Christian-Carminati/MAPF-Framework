import json
import random
from abc import ABC, abstractmethod
from typing import Dict, List
from robot_states import RobotManager

class GoalSelectorStrategy(ABC):
    @abstractmethod
    def select_goals(self, robot_manager: RobotManager, active_robots: List[str], current_positions: Dict[str, int], nodes_by_id: Dict[int, any]) -> Dict[str, int]:
        """
        Select a goal for each robot in the active_robots set.

        Args:
            robot_manager: The RobotManager object that contains the robot states
            active_robots: The list of active robots
            current_positions: A dictionary mapping robot ids to their current node ids
            nodes_by_id: A dictionary mapping node ids to their Node objects

        Returns:
            A dictionary mapping robot ids to their goal node ids
        """


class FarthestGoalStrategy(GoalSelectorStrategy):
    def select_goals(self, robot_manager: RobotManager, active_robots: List[str], current_positions: Dict[str, int], nodes_by_id: Dict[int, any]) -> Dict[str, int]:
        """
        Select a goal for each robot in the active_robots set.

        The goal is chosen as the node farthest from the current position in the graph.

        Args:
            robot_manager: The RobotManager object that contains the robot states
            active_robots: The list of active robots
            current_positions: A dictionary mapping robot ids to their current node ids
            nodes_by_id: A dictionary mapping node ids to their Node objects

        Returns:
            A dictionary mapping robot ids to their newly selected goal node ids
        """
        goals = {}
        
        for robot in active_robots:
            current_node_id = current_positions[robot]
            """Choose target node farthest from current position in the graph"""
            current_node = nodes_by_id[current_node_id]
            
            if not current_node.edges:
                return current_node_id
            
            farthest_node_id = current_node_id
            max_distance = 0
            
            # Dijkstra's algorithm to find the farthest node
            for node_id in nodes_by_id:
                if node_id == current_node_id or node_id in goals.values():
                    continue
                
                distance = self._dijkstra(current_node_id, node_id, nodes_by_id)
                if distance > max_distance:
                    max_distance = distance
                    farthest_node_id = node_id
            
            if farthest_node_id == current_node_id:
                return random.choice([edge[0] for edge in current_node.edges])
            
            robot_manager.robot_states[robot]['current_goal'] = farthest_node_id
            goals[robot] = farthest_node_id
            
        return goals
    
    def _dijkstra(self, start, end, nodes_by_id):
        visited = {node_id: False for node_id in nodes_by_id}
        distance = {node_id: 0 for node_id in nodes_by_id}
        queue = []
        
        queue.append(start)
        visited[start] = True
        
        while queue:
            node_id = queue.pop(0)
            
            if node_id == end:
                return distance[node_id]
            
            for edge in nodes_by_id[node_id].edges:
                neighbor_id = edge[0]
                if not visited[neighbor_id]:
                    visited[neighbor_id] = True
                    distance[neighbor_id] = distance[node_id] + 1
                    queue.append(neighbor_id)
        
        return -1


class RandomGoalStrategy(GoalSelectorStrategy):
    def select_goals(self,robot_manager: RobotManager,active_robots: List[str],current_positions: Dict[str, int], nodes_by_id: Dict[int, any]) -> Dict[str, int]:
        """
        Selects a random target node in the graph for each robot.

        Args:
        - robot_manager: The robot manager containing the state of each robot.
        - active_robots: The list of active robots.
        - current_positions: The current position of each robot as a dictionary of robot_id -> node_id.
        - nodes_by_id: The graph as a dictionary of node_id -> Node.

        Returns:
        - A dictionary of robot_id -> node_id, mapping each robot to its selected target node.
        """
        goals = {}
        
        for robot in active_robots:
            current_node_id = current_positions[robot]
            """Choose a random target node in the graph"""
            current_node = nodes_by_id[current_node_id]
            
            if not current_node.edges:
                return current_node_id
            
            random_node_id = current_node_id
            
            while random_node_id == current_node_id or random_node_id in goals.values():
                random_node_id = random.choice(list(nodes_by_id.keys()))
            
            robot_manager.robot_states[robot]['current_goal'] = random_node_id
            goals[robot] = random_node_id
            
        return goals


class EquidistantGoalStrategy(GoalSelectorStrategy):
    def select_goals(self,robot_manager: RobotManager,active_robots: List[str],current_positions: Dict[str, int],nodes_by_id: Dict[int, any]) -> Dict[str, int]:
        """
        Selects a target node approximately equidistant from the current position
        in the graph for each robot.

        Args:
            robot_manager: The robot manager containing the state of each robot.
            active_robots: The list of active robots.
            current_positions: The current position of each robot as a dictionary of robot_id -> node_id.
            nodes_by_id: The graph as a dictionary of node_id -> Node.

        Returns:
            A dictionary of robot_id -> node_id, mapping each robot to its selected target node.
        """
        goals = {}
        
        for robot in active_robots:
            current_node_id = current_positions[robot]
            """Choose target node approximately equidistant from current position in the graph"""
            current_node = nodes_by_id[current_node_id]
            
            if not current_node.edges:
                # No neighbors, stay in place
                robot_manager.robot_states[robot]['current_goal'] = current_node_id
                goals[robot] = current_node_id
                continue
            
            target_distance = max(1, len(nodes_by_id) // 2)
            equidistant_node_id = None
            best_diff = None

            # Dijkstra's algorithm to find the node whose distance from current_node
            # is closest to target_distance, skipping already assigned goals.
            for node_id in nodes_by_id:
                if node_id == current_node_id or node_id in goals.values():
                    continue

                distance = self._dijkstra(current_node_id, node_id)
                if distance < 0:
                    continue

                diff = abs(distance - target_distance)
                if best_diff is None or diff < best_diff:
                    best_diff = diff
                    equidistant_node_id = node_id

            # Fallback to a neighbor if no suitable node found
            if equidistant_node_id is None:
                equidistant_node_id = random.choice([edge[0] for edge in current_node.edges])

            robot_manager.robot_states[robot]['current_goal'] = equidistant_node_id
            goals[robot] = equidistant_node_id
            
        return goals
    
    def _dijkstra(self, start, end, nodes_by_id):
        visited = {node_id: False for node_id in nodes_by_id}
        distance = {node_id: 0 for node_id in nodes_by_id}
        queue = []
        
        queue.append(start)
        visited[start] = True
        
        while queue:
            node_id = queue.pop(0)
            
            if node_id == end:
                return distance[node_id]
            
            for edge in nodes_by_id[node_id].edges:
                neighbor_id = edge[0]
                if not visited[neighbor_id]:
                    visited[neighbor_id] = True
                    distance[neighbor_id] = distance[node_id] + 1
                    queue.append(neighbor_id)
        
        return -1

class PrefixedGoalStrategy(GoalSelectorStrategy):
    def __init__(self, file_path: str):
        """
        Constructor to initialize the PrefixedGoalStrategy

        Args:
            file_path (str): The path to the JSON file containing the prefixed goals.

        """
        with open(file_path) as f:
            self.goals = json.load(f)
    
    def select_goals(self, robot_manager: RobotManager, active_robots: List[str],current_positions: Dict[str, int], nodes_by_id: Dict[int, any] ) -> Dict[str, int]:
        """
        Selects prefixed goals for each robot in the active_robots set.

        Args:
            robot_manager: The RobotManager object that contains the robot states.
            active_robots: The list of active robots.
            current_positions: A dictionary mapping robot ids to their current node ids.
            nodes_by_id: A dictionary mapping node ids to their Node objects.

        Returns:
            A dictionary mapping robot ids to their prefixed goal node ids.
        """
        goals = {}
        
        for robot in active_robots:
            if robot in self.goals:
                goal_id = self.goals[robot][-1]
                if goal_id in nodes_by_id:
                    robot_manager.robot_states[robot]['current_goal'] = goal_id
                    goals[robot] = goal_id
                else:
                    raise ValueError(f"Goal {goal_id} for robot {robot} not found in the graph")
        
        return goals
class GoalSelector:
    def __init__(self, strategy: GoalSelectorStrategy):
        self.strategy = strategy
    
    def select_goals(
        self,
        robot_manager: RobotManager,
        active_robots: List[str],
        current_positions: Dict[str, int],
        nodes_by_id: Dict[int, any]
    ) -> Dict[str, int]:
        """
        Selects goals for each robot in the active_robots set using the configured strategy.

        Args:
            robot_manager: The RobotManager object that contains the robot states.
            active_robots: The list of active robots.
            current_positions: A dictionary mapping robot ids to their current node ids.
            nodes_by_id: A dictionary mapping node ids to their Node objects.

        Returns:
            A dictionary mapping robot ids to their selected goal node ids.
        """
        return self.strategy.select_goals(robot_manager, active_robots, current_positions, nodes_by_id)

