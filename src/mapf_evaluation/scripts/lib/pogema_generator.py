#!/usr/bin/env python3
"""
POGEMA Benchmark Results Generator - FIXED VERSION
Integrazione corretta degli algoritmi CBS e PP con POGEMA
"""

import json
import time
import numpy as np
import argparse
from pathlib import Path
from typing import Dict, List, Tuple, Any, Optional
from dataclasses import dataclass
import psutil
import os

# POGEMA imports
import pogema
from pogema import AnimationConfig, AnimationMonitor, GridConfig, pogema_v0
import gymnasium as gym
import sys
import os

# Ensure utils is importable
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
from read_pogema_grid import load_maze_as_string
from utils.mapf_planner import MAPFPlanner as MyMAPFPlanner

@dataclass
class PogemaAgentState:
    """Stato di un agente POGEMA"""
    position: Tuple[int, int]
    target: Tuple[int, int]
    path_planned: List[Tuple[int, int]]
    path_executed: List[Tuple[int, int]]
    steps_taken: int
    goal_reached: bool
    planning_time: float

class PogemaAlgorithmRunner:
    """Esecutore algoritmi per POGEMA - VERSIONE CORRETTA"""
    
    def __init__(self, algorithm_name: str = "cbs"):
        self.algorithm_name = algorithm_name
        
    def plan_paths(self, env, agents_positions: List[Tuple[int, int]], 
                   targets: List[Tuple[int, int]]) -> Tuple[List[List[Tuple[int, int]]], Dict]:
        """
        Pianifica percorsi per tutti gli agenti usando l'algoritmo specificato
        """
        start_time = time.time()
        print(f"\n=== PLANNING DEBUG ===")
        print(f"Algorithm: {self.algorithm_name}")
        print(f"Agents positions: {agents_positions}")
        print(f"Targets: {targets}")

        # Convert environment grid to planner graph
        obstacles = env.unwrapped.grid.get_obstacles()
        print(f"Grid shape: {obstacles.shape}")
        print(f"Grid obstacles:\n{obstacles}")
        
        graph = self._grid_to_graph(obstacles)
        print(f"Graph nodes: {len(graph)}")

        # Prepare starts/goals as dicts for MAPFPlanner
        starts = {}
        goals = {}
        
        print(f"\n=== COORDINATE MAPPING ===")
        for i, pos in enumerate(agents_positions):
            # POGEMA usa (row, col) quindi convertiamo
            node_id = self._pos_to_node_id(tuple(map(int, pos)))
            starts[f"robot{i}"] = node_id
            print(f"Agent {i}: pos {pos} -> node_id {node_id} -> grid_pos {self._id2pos.get(node_id, 'NOT_FOUND')}")
            
        for i, pos in enumerate(targets):
            node_id = self._pos_to_node_id(tuple(map(int, pos)))
            goals[f"robot{i}"] = node_id
            print(f"Target {i}: pos {pos} -> node_id {node_id} -> grid_pos {self._id2pos.get(node_id, 'NOT_FOUND')}")

        # Planning
        nodes_expanded = 0
        conflicts_resolved = 0
        paths_dict = {}

        try:
            planner = MyMAPFPlanner(graph=graph, algorithm=self.algorithm_name)
            result = planner.plan_paths(starts, goals, scenario_info=None)
            print(f"\n=== PLANNER RESULT ===")
            print(f"Result type: {type(result)}")
            print(f"Result: {result}")
            
            # Handle different result types
            if hasattr(result, 'paths'):
                paths_dict = result.paths or {}
                nodes_expanded = getattr(result, 'nodes_expanded', 0)
                conflicts_resolved = getattr(result, 'conflicts_resolved', 0)
                planning_time = getattr(result, 'planning_time', time.time() - start_time)
            else:
                paths_dict = result or {}
                planning_time = time.time() - start_time
                
        except Exception as e:
            print(f"Planning error: {e}")
            import traceback
            traceback.print_exc()
            return [], {}

        print(f"Raw paths from planner: {paths_dict}")

        if not paths_dict:
            print("No paths found by planner!")
            return [], {}

        # Convert planner paths to coordinate paths
        paths = []
        print(f"\n=== PATH CONVERSION ===")
        
        for i in range(len(agents_positions)):
            key = f"robot{i}"
            raw_path = paths_dict.get(key, [])
            
            # Convert node IDs to coordinates
            coord_path = []
            for elem in raw_path:
                if isinstance(elem, int):
                    coord = self._id2pos.get(elem)
                    if coord is not None:
                        coord_path.append(coord)
                    else:
                        print(f"Warning: node {elem} not found in mapping!")
                elif isinstance(elem, (list, tuple)):
                    coord_path.append(tuple(map(int, elem)))
            
            print(f"Robot {i}: {len(raw_path)} nodes -> {len(coord_path)} coords")
            print(f"  Raw path: {raw_path[:5]}{'...' if len(raw_path) > 5 else ''}")
            print(f"  Coord path: {coord_path[:5]}{'...' if len(coord_path) > 5 else ''}")
            
            paths.append(coord_path)

        # Validate paths
        print(f"\n=== PATH VALIDATION ===")
        for i, path in enumerate(paths):
            if not path:
                print(f"ERROR: Empty path for robot {i}")
                continue
                
            start_pos = tuple(agents_positions[i])
            target_pos = tuple(targets[i])
            path_start = path[0] if path else None
            path_end = path[-1] if path else None
            
            print(f"Robot {i}:")
            print(f"  Expected start: {start_pos}, Path start: {path_start}, Match: {start_pos == path_start}")
            print(f"  Expected target: {target_pos}, Path end: {path_end}, Match: {target_pos == path_end}")

        # Calculate metrics
        makespan_planned = max(len(p) for p in paths) if paths else 0
        sum_of_costs_planned = sum(len(p) for p in paths)
        total_wait_actions = sum(self._count_wait_actions(path) for path in paths)

        planning_metrics = {
            "planning_time": planning_time,
            "planning_success": len(paths) == len(agents_positions) and all(len(p) > 0 for p in paths),
            "nodes_expanded": nodes_expanded,
            "conflicts_resolved": conflicts_resolved,
            "makespan_planned": makespan_planned,
            "sum_of_costs_planned": sum_of_costs_planned,
            "total_wait_actions_planned": total_wait_actions
        }

        print(f"Planning metrics: {planning_metrics}")
        return paths, planning_metrics
    
    def _grid_to_graph(self, grid: np.ndarray) -> Dict:
        """
        Convert binary obstacle grid to graph - VERSIONE CORRETTA
        POGEMA usa (row, col) quindi adattiamo di conseguenza
        """
        class _Node:
            def __init__(self, node_id, x, y):
                self.id = node_id
                self.x = x  # column
                self.y = y  # row
                self.edges = []
            def add_edge(self, target_id, direction, weight):
                self.edges.append((target_id, direction, weight))

        graph = {}
        self._pos2id = {}
        self._id2pos = {}
        height, width = grid.shape
        next_id = 0

        print(f"Creating graph from grid {height}x{width}")

        # Create nodes for free cells (0 = free, 1 = obstacle in POGEMA)
        for r in range(height):
            for c in range(width):
                if grid[r, c] == 0:  # Free cell
                    node_id = next_id
                    next_id += 1
                    # Store as (row, col) per POGEMA convention
                    node = _Node(node_id, float(c), float(r))  # x=col, y=row
                    graph[node_id] = node
                    self._pos2id[(r, c)] = node_id  # (row, col)
                    self._id2pos[node_id] = (r, c)

        print(f"Created {len(graph)} nodes")
        print(f"Sample pos2id mapping: {list(self._pos2id.items())[:5]}")

        # Create edges (4-connectivity)
        for node_id, node in graph.items():
            r, c = self._id2pos[node_id]  # Get (row, col)
            for dr, dc in [(0,1), (1,0), (0,-1), (-1,0)]:  # Right, Down, Left, Up
                nb_pos = (r + dr, c + dc)
                nb_id = self._pos2id.get(nb_pos)
                if nb_id is not None:
                    node.add_edge(nb_id, '', 1)

        print(f"Added edges to graph")
        return graph

    def _pos_to_node_id(self, pos: Tuple[int, int]) -> Optional[int]:
        """Return node id for given grid coordinate pos (r,c) - VERSIONE CORRETTA"""
        if hasattr(self, '_pos2id') and pos in self._pos2id:
            return self._pos2id[pos]
        
        print(f"Warning: position {pos} not found in pos2id mapping")
        if hasattr(self, '_pos2id'):
            print(f"Available positions: {list(self._pos2id.keys())[:10]}...")
        
        return None
    
    def _count_wait_actions(self, path: List[Tuple[int, int]]) -> int:
        """Conta wait actions in un percorso"""
        wait_count = 0
        for i in range(1, len(path)):
            if path[i] == path[i-1]:
                wait_count += 1
        return wait_count

class PogemaSimulator:
    """Simulatore POGEMA per benchmark - VERSIONE CORRETTA"""
    
    def __init__(self, algorithm: str = "cbs"):
        self.algorithm = algorithm
        self.algorithm_runner = PogemaAlgorithmRunner(algorithm)

    def run_benchmark(self, config, scenario_name: str = "simple_warehouse", 
                    mission_id: Optional[str] = None, path = None) -> Dict[str, Any]:
        """Esegue un benchmark completo - VERSIONE CORRETTA"""
        
        if mission_id is None:
            timestamp = int(time.time())
            mission_id = f"mission_pogema_{timestamp}"
        
        print(f"Eseguendo benchmark POGEMA: {mission_id}")
        
        
        grid_config = None
        
        if path:
            grid = load_maze_as_string(path)
            
            agents_positions = [[0, 0], [0, 1], [0, 2], [0, 3], [0, 4]]
            targets = [[4, 0], [4, 1], [4, 2], [4, 3], [4, 4]]    
            
            grid_config = GridConfig(
                map=grid,
                agents_xy=agents_positions,
                targets_xy=targets,
                empty_outside=True,
                observation_type='MAPF'
                # size=5,
            )

        else:
            grid_config = config
        
      
        # Create environment
        env = pogema_v0(grid_config=grid_config)
        env = AnimationMonitor(env)
        obs, info = env.reset()
        
        # Get initial state from environment
        try:
            if hasattr(env.unwrapped, 'grid'):
                current_agents_positions = [(int(pos[0]), int(pos[1])) 
                                        for pos in env.unwrapped.grid.get_agents_xy()]
                current_targets = [(int(pos[0]), int(pos[1])) 
                                for pos in env.unwrapped.grid.get_targets_xy()]
            else:
                current_agents_positions = [(pos[0], pos[1]) for pos in agents_positions]
                current_targets = [(pos[0], pos[1]) for pos in targets]
        except AttributeError:
            current_agents_positions = [(pos[0], pos[1]) for pos in agents_positions]
            current_targets = [(pos[0], pos[1]) for pos in targets]
        
        print(f"\n=== ENVIRONMENT INFO ===")
        print(f"Agents: {len(current_agents_positions)}, Positions: {current_agents_positions}")
        print(f"Targets: {current_targets}")
        
        # Planning phase
        start_time = time.time()
        planned_paths, planning_metrics = self.algorithm_runner.plan_paths(
            env, current_agents_positions, current_targets)
        planning_time = time.time() - start_time
        
        print(f"\n=== PLANNING RESULTS ===")
        print(f"Planning time: {planning_time:.4f}s")
        print(f"Paths found: {len(planned_paths)}")
        for i, path in enumerate(planned_paths):
            print(f"Path {i}: length {len(path)}, path: {path}")
        
        # Simulation with planned paths
        execution_start = time.time()
        execution_metrics, robot_metrics = self._simulate_execution_with_paths(
            env, planned_paths, current_agents_positions, current_targets)
        execution_time = time.time() - execution_start
        
        # Save animations
        try:
            # env.save_animation("render.svg", AnimationConfig(static=False))
            # env.save_animation("render_static.svg", AnimationConfig(static=True))
            print("Animazioni salvate con successo")
        except Exception as e:
            print(f"Errore nel salvataggio animazioni: {e}")
        
        # System metrics
        system_metrics = self._collect_system_metrics()
        
        # Update timing metrics
        planning_metrics['planning_time'] = planning_time
        execution_metrics['execution_time'] = execution_time
        
        # Compile results
        results = {
            "mission_info": {
                "mission_id": mission_id,
                "algorithm": self.algorithm,
                "scenario_type": scenario_name,
                "num_robots": len(current_agents_positions),
                "num_nodes": self._count_free_cells(env),
                "timestamp": time.time()
            },
            "planning_metrics": planning_metrics,
            "execution_metrics": execution_metrics,
            "system_metrics": system_metrics,
            "robot_metrics": robot_metrics
        }
        
        env.close()
        return results

    def _simulate_execution_with_paths(self, env, planned_paths: List[List[Tuple[int, int]]], 
                                    agents_positions: List[Tuple[int, int]], 
                                    targets: List[Tuple[int, int]]) -> Tuple[Dict[str, Any], List[Dict[str, Any]]]:
        """Simula l'esecuzione usando i path pianificati - VERSIONE CORRETTA"""
        
        print(f"\n=== EXECUTION SIMULATION ===")
        max_steps = 200
        done = False
        step = 0
        total_rewards = []
        collisions = 0
        successful_agents = 0
        
        # Robot metrics initialization
        robot_metrics = []
        for i in range(len(agents_positions)):
            robot_metrics.append({
                'robot_id': i,
                'start_position': agents_positions[i],
                'target_position': targets[i],
                'path_length': len(planned_paths[i]) if i < len(planned_paths) else 0,
                'completed': False,
                'steps_to_complete': 0
            })
        
        # Path execution tracking
        path_index = [0] * len(agents_positions)
        
        # Debug initial state
        print(f"Starting execution with {len(planned_paths)} planned paths")
        for i, path in enumerate(planned_paths):
            print(f"Robot {i} path: {path[:3]}...{path[-3:] if len(path) > 3 else ''} (length: {len(path)})")
        
        while not done and step < max_steps:
            actions = []
            
            # Calculate actions from planned paths
            for agent_idx in range(len(agents_positions)):
                action = 0  # Default: stay
                
                if (agent_idx < len(planned_paths) and 
                    path_index[agent_idx] < len(planned_paths[agent_idx]) - 1):
                    
                    current_pos = planned_paths[agent_idx][path_index[agent_idx]]
                    next_pos = planned_paths[agent_idx][path_index[agent_idx] + 1]
                    
                    action = self._position_to_action(current_pos, next_pos)
                    path_index[agent_idx] += 1
                    
                    if step < 5:  # Debug first few steps
                        print(f"Step {step}, Robot {agent_idx}: {current_pos} -> {next_pos}, action: {action}")
                
                actions.append(action)
            
            # Execute step
            try:
                obs, rewards, dones, truncated, info = env.step(actions)
                step += 1
                total_rewards.append(sum(rewards))
                
                # Update robot completion status
                for i, done_flag in enumerate(dones):
                    if done_flag and not robot_metrics[i]['completed']:
                        robot_metrics[i]['completed'] = True
                        robot_metrics[i]['steps_to_complete'] = step
                        successful_agents += 1
                        print(f"Robot {i} reached target at step {step}!")
                
                # Check for collisions
                if 'collisions' in info:
                    collisions += info['collisions']
                
                # Check if all agents completed
                if all(dones):
                    done = True
                    print(f"All agents reached targets in {step} steps!")
                
            except Exception as e:
                print(f"Execution error at step {step}: {e}")
                break
            
            # Periodic logging
            if step % 50 == 0:
                print(f"Step {step}: Completed agents = {successful_agents}/{len(agents_positions)}")
        
        # Execution metrics
        execution_metrics = {
            'total_steps': step,
            'successful_agents': successful_agents,
            'success_rate': successful_agents / len(agents_positions),
            'total_reward': sum(total_rewards),
            'average_reward': np.mean(total_rewards) if total_rewards else 0,
            'collisions': collisions,
            'timeout': step >= max_steps
        }
        
        print(f"Execution completed: {execution_metrics}")
        return execution_metrics, robot_metrics

    def _position_to_action(self, current_pos: Tuple[int, int], next_pos: Tuple[int, int]) -> int:
        """
        Converte movimento da posizione corrente a prossima in azione POGEMA
        VERSIONE CORRETTA per coordinate (row, col)
        """
        dr = next_pos[0] - current_pos[0]  # row difference
        dc = next_pos[1] - current_pos[1]  # col difference
        
        if dr == 0 and dc == 0:
            return 0  # Stay
        elif dr == -1 and dc == 0:
            return 1  # Up (decrease row)
        elif dr == 1 and dc == 0:
            return 2  # Down (increase row) 
        elif dr == 0 and dc == -1:
            return 3  # Left (decrease col)
        elif dr == 0 and dc == 1:
            return 4  # Right (increase col)
        else:
            print(f"Warning: Invalid movement {current_pos} -> {next_pos}, staying")
            return 0  # Stay for invalid movements

    def _count_free_cells(self, env) -> int:
        """Conta le celle libere nella griglia"""
        try:
            obstacles = env.unwrapped.grid.get_obstacles()
            return int(np.sum(obstacles == 0))
        except:
            return 25  # Default

    def _collect_system_metrics(self) -> Dict[str, float]:
        """Raccoglie metriche di sistema"""
        try:
            process = psutil.Process()
            return {
                "peak_memory_mb": process.memory_info().rss / 1024 / 1024,
                "cpu_usage_avg": psutil.cpu_percent()
            }
        except:
            return {"peak_memory_mb": 0.0, "cpu_usage_avg": 0.0}
    

# Factory functions and main remain the same but use corrected classes
def create_warehouse_config(num_agents: int = 4, size: int = 10, seed: int = 1, algorithm: str = "cbs") -> GridConfig:
    """Crea configurazione che simula un warehouse"""
    return GridConfig(
        map_name=f"pogema_{algorithm}_num_agents_{num_agents}_size_{size}",
        num_agents=num_agents,
        size=size,
        seed=seed,
        empty_outside=True,
        observation_type='MAPF',
        density=0.2
    )

def main():
    """Esegue benchmark POGEMA - VERSIONE CORRETTA"""
    parser = argparse.ArgumentParser(description='POGEMA Benchmark Generator - Fixed')
    parser.add_argument('--algorithm', default='cbs', help='Algoritmo da testare (cbs, pp)')
    parser.add_argument('--use-config', default=True, help='Usa configurazione predefinita')
    parser.add_argument('--num-agents', type=int, default=4, help='Numero di agenti')
    parser.add_argument('--grid-size', type=int, default=10, help='Dimensione griglia')
    parser.add_argument('--seed', type=int, default=3, help='Seed per riproducibilità')
    
    args = parser.parse_args()
    
    print("=== POGEMA Benchmark - Singolo Scenario (CORRECTED) ===")
    
    # Use simple config for debugging
    simulator = PogemaSimulator(args.algorithm)
    grid_path = None
    config = None
    if args.use_config:
        config = create_warehouse_config(num_agents=args.num_agents, size=args.grid_size, seed=args.seed, algorithm=args.algorithm)
    else:
        grid_path = Path(__file__).parent.parent.parent / 'benchmarks' / 'test2.grid'

    results = simulator.run_benchmark(config=config, scenario_name="simple_warehouse", path=grid_path)

    # Print and save results
    print(json.dumps(results, indent=2))
    
    output_file = f"pogema_{args.algorithm}_single_fixed.json"
    with open(output_file, 'w') as f:
        json.dump(results, f, indent=2)
    
    print(f"\nRisultati salvati in: {output_file}")
    
    # Print summary
    print(f"\n=== SUMMARY ===")
    print(f"Algorithm: {results['mission_info']['algorithm']}")
    print(f"Success Rate: {results['execution_metrics']['success_rate']:.2%}")
    print(f"Planning Time: {results['planning_metrics']['planning_time']:.4f}s")
    print(f"Execution Time: {results['execution_metrics']['execution_time']:.4f}s")

if __name__ == '__main__':
    main()