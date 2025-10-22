from collections import defaultdict
import json
import os
import threading
import time
import statistics
import psutil
from enum import Enum
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Any, Union

from ament_index_python import get_package_share_directory


class MissionPhase(Enum):
    """Phases of a MAPF mission"""
    PLANNING = "planning"
    EXECUTING = "executing"
    COMPLETED = "completed"
    FAILED = "failed"

class MetricsEvent(Enum):
    """Types of events for metrics tracking"""
    MISSION_START = "mission_start"
    WAIT_START = "wait_start"
    GOAL_REACHED = "goal_reached"
    NAVIGATION_PROGRESS = "navigation_progress"
    NAVIGATION_FAILURE = "navigation_failure"
    MISSION_FAILED = "mission_failed"
@dataclass
class RobotMetrics:
    """Per-robot execution metrics"""
    robot_id: str
    planned_path_length: int = 0
    planned_wait_actions: int = 0
    start_time: float = 0.0
    end_time: float = 0.0
    goal_reached: bool = False
    avg_velocity: float = 0.0
    total_distance: float = 0.0

@dataclass
class MachineMetrics:
    """Per-machine system metrics"""
    machine_id: str
    cpu_usage_avg: float = 0.0
    cpu_usage_max: float = 0.0
    memory_usage_avg: float = 0.0
    memory_usage_max: float = 0.0
    active_robots: List[str] = field(default_factory=list)

@dataclass 
class MissionMetrics:
    """Complete mission metrics"""
    mission_id: str
    algorithm: str
    scenario_type: str
    num_robots: int
    num_nodes: int
    
    # Planning metrics
    planning_time: float = 0.0
    planning_success: bool = False
    nodes_expanded: int = 0
    conflicts_resolved: int = 0
    
    # Execution metrics
    mission_start_time: float = 0.0
    mission_end_time: float = 0.0
    mission_duration: float = 0.0
    makespan_planned: int = 0
    
    # Solution quality
    sum_of_costs_planned: int = 0
    total_wait_actions_planned: int = 0
    # Success metrics
    robots_reached_goal: int = 0
    mission_success_rate: float = 0.0
    

    
    # System monitoring
    memory_usage_avg: float = 0.0
    cpu_usage_avg: float = 0.0

    cpu_usage_max: float = 0.0
    peak_memory_mb: float = 0.0
   
    
    # Per-robot data
    robot_metrics: Dict[str, RobotMetrics] = field(default_factory=dict)
    # Per-machine data
    machine_metrics: Dict[str, MachineMetrics] = field(default_factory=dict)


class MAPFMetricsCollector:
   
    def __init__(self, logger=None):
        self.logger = logger
        self.lock = threading.Lock()
        
        # Mission tracking
        self.active_missions: Dict[str, MissionMetrics] = {}
        self.completed_missions: List[MissionMetrics] = []
        
        # System monitoring
        self.process = psutil.Process()
        self.system_monitor_active = False
        
        self.system_metrics_history = []
        self.metrics_collection_interval = 1.0  # secondi
        self.start_system_monitoring()
        
        # Aggregated statistics
        self.algorithm_stats = defaultdict(lambda: {
            'total_missions': 0,
            'successful_missions': 0,
            'avg_planning_time': 0.0,
            'avg_mission_duration': 0.0,
            'avg_success_rate': 0.0
        })
        
        self.output_dir = os.path.expanduser(
            "~/ros_workspace/src/mapf_evaluation/mission_data"
        )
        if not os.path.exists(self.output_dir):
            os.makedirs(self.output_dir)

        self.logger.info(f"|METRICS| Writing mission data to {self.output_dir}")
    
    def start_mission(self, mission_id: str, algorithm: str, scenario_type: str, 
                     robot_list: List[str], num_nodes: int) -> None:
        """Start tracking a new MAPF mission"""
        with self.lock:
            mission = MissionMetrics(
                mission_id=mission_id,
                algorithm=algorithm,
                scenario_type=scenario_type,
                num_robots=len(robot_list),
                num_nodes=num_nodes,
                mission_start_time=time.time()
            )
            
            # Initialize per-robot metrics
            for robot_id in robot_list:
                mission.robot_metrics[robot_id] = RobotMetrics(
                    robot_id=robot_id,
                    start_time=time.time()
                )
            
            self.active_missions[mission_id] = mission
            
            if self.logger:
                self.logger.info(f"|METRICS| Started mission {mission_id} with {len(robot_list)} robots")
    
    def record_planning_phase(self, mission_id: str, planning_time: float, 
                            success: bool, paths: Optional[Dict] = None,
                            nodes_expanded: int = 0, conflicts_resolved: int = 0) -> None:
        """Record planning phase metrics"""
        with self.lock:
            if mission_id not in self.active_missions:
                return
                
            mission = self.active_missions[mission_id]
            mission.planning_time = planning_time
            mission.planning_success = success
            mission.nodes_expanded = nodes_expanded
            mission.conflicts_resolved = conflicts_resolved
            
            if success and paths:
                # Analyze planned paths
                path_lengths = [len(path) for path in paths.values()]
                mission.makespan_planned = max(path_lengths)
                mission.sum_of_costs_planned = sum(path_lengths)
                
                # Count planned wait actions
                total_waits = 0
                for robot_id, path in paths.items():
                    wait_actions = sum(1 for i in range(1, len(path)) if path[i] == path[i-1])
                    total_waits += wait_actions
                    
                    if robot_id in mission.robot_metrics:
                        mission.robot_metrics[robot_id].planned_path_length = len(path)
                        mission.robot_metrics[robot_id].planned_wait_actions = wait_actions
                
                mission.total_wait_actions_planned = total_waits
            
            if self.logger:
                self.logger.info(f"|METRICS| Planning phase recorded for mission {mission_id}: "
                               f"success={success}, time={planning_time:.3f}s")
    
    def update_robot_execution(self, mission_id: str, robot_id: str, 
                             current_position: Any, velocity: float = 0.0,
                             navigation_failure: bool = False) -> None:
        """Update real-time robot execution metrics"""
        with self.lock:
            if mission_id not in self.active_missions:
                return
                
            mission = self.active_missions[mission_id]
            if robot_id not in mission.robot_metrics:
                return
                
            robot_metrics = mission.robot_metrics[robot_id]
            
            
            # Update velocity tracking (running average)
            if robot_metrics.avg_velocity == 0.0:
                robot_metrics.avg_velocity = velocity
            else:
                robot_metrics.avg_velocity = (robot_metrics.avg_velocity * 0.9) + (velocity * 0.1)
    
    def record_robot_goal_reached(self, mission_id: str, robot_id: str,average_velocity: float = 0.0,
                                total_distance: float = 0.0) -> None:
        """Record when a robot reaches its goal"""
        with self.lock:
            if mission_id not in self.active_missions:
                return
                
            mission = self.active_missions[mission_id]
            if robot_id not in mission.robot_metrics:
                return
                
            robot_metrics = mission.robot_metrics[robot_id]
            robot_metrics.goal_reached = True
            robot_metrics.end_time = time.time()
            
            robot_metrics.avg_velocity = average_velocity
            robot_metrics.total_distance = total_distance
            
            mission.robots_reached_goal += 1
            
            if self.logger:
                self.logger.info(f"|METRICS| Robot {robot_id} reached goal in mission {mission_id}")
                self.logger.info(f"|METRICS| Robots reached goal: {mission.robots_reached_goal}/{mission.num_robots}")
            
            # Check if mission is complete
            if mission.robots_reached_goal == mission.num_robots:
                
                self._complete_mission(mission_id)
                
                if len(self.completed_missions) % 3 == 0: # ogni 3 missioni genera il report
                    self.logger.info(f"|METRICS| Completed missions: {len(self.completed_missions)}")
                    self.export_aggregate_statistics(self.output_dir + f"/aggregate_statistics_{len(self.completed_missions)}.json")
                   
    def record_mission_failure(self, mission_id: str, reason: str = "") -> None:
        """Record mission failure"""
        with self.lock:
            if mission_id not in self.active_missions:
                return
                
            mission = self.active_missions[mission_id]
            mission.mission_end_time = time.time()
            mission.mission_duration = mission.mission_end_time - mission.mission_start_time
            mission.mission_success_rate = 0.0
            
            if self.logger:
                self.logger.info(f"|METRICS| Mission {mission_id} failed: {reason}")
            
            self._finalize_mission_metrics(mission)
            self.completed_missions.append(mission)
            del self.active_missions[mission_id]
    
    def _complete_mission(self, mission_id: str) -> None:
        """Complete mission when all robots reach goals"""
        mission = self.active_missions[mission_id]
        mission.mission_end_time = time.time()
        mission.mission_duration = mission.mission_end_time - mission.mission_start_time
        mission.mission_success_rate = mission.robots_reached_goal / mission.num_robots
        
        self._finalize_mission_metrics(mission)
        
        if self.logger:
            self.logger.info(f"|METRICS| Mission {mission_id} completed successfully! "
                           f"Duration: {mission.mission_duration:.2f}s")
        
        # Move to completed missions
        self.completed_missions.append(mission)
        del self.active_missions[mission_id]
        
        # Update algorithm statistics
        self._update_algorithm_stats(mission)
        
        # Export mission data
        self._export_mission_data(mission)
    
    def start_system_monitoring(self):
        """Avvia il monitoraggio continuo del sistema"""
        import threading
        self.system_monitor_active = True
        
        def monitor_system():
            while self.system_monitor_active:
                try:
                    cpu_percent = psutil.cpu_percent(interval=None)
                    memory_mb = self.process.memory_info().rss / 1024 / 1024
                    
                    self.system_metrics_history.append({
                        'timestamp': time.time(),
                        'cpu_percent': cpu_percent,
                        'memory_mb': memory_mb
                    })
                    
                    # Mantieni solo gli ultimi 1000 campioni
                    if len(self.system_metrics_history) > 1000:
                        self.system_metrics_history = self.system_metrics_history[-1000:]
                    
                    time.sleep(self.metrics_collection_interval)
                except Exception as e:
                    if self.logger:
                        self.logger.error(f"Error in system monitoring: {e}")
                    break
        
        self.monitor_thread = threading.Thread(target=monitor_system, daemon=True)
        self.monitor_thread.start()

    def stop_system_monitoring(self):
        """Ferma il monitoraggio del sistema"""
        self.system_monitor_active = False
    
    
    def update_machine_system_metrics(self, mission_id: str, machine_id: str, 
                                 robot_names: List[str], cpu_percent: float, memory_mb: float):
        """Aggiorna le metriche di sistema per una macchina specifica"""
        with self.lock:
            if mission_id not in self.active_missions:
                return
                
            mission = self.active_missions[mission_id]
            
            # Inizializza metriche macchina se non esistono
            if machine_id not in mission.machine_metrics:
                mission.machine_metrics[machine_id] = MachineMetrics(
                    machine_id=machine_id,
                    active_robots=[]
                )
            
            machine_metrics = mission.machine_metrics[machine_id]
            
            # self.logger.info(f"|METRICS| Machine {machine_id} metrics: {mission.machine_metrics}")
            
            for robot_name in robot_names:
                if robot_name not in machine_metrics.active_robots:
                    machine_metrics.active_robots.append(robot_name)
            # Aggiorna metriche CPU
            if machine_metrics.cpu_usage_max < cpu_percent:
                machine_metrics.cpu_usage_max = cpu_percent
            
            if machine_metrics.cpu_usage_avg == 0.0:
                machine_metrics.cpu_usage_avg = cpu_percent
            else:
                machine_metrics.cpu_usage_avg = (machine_metrics.cpu_usage_avg * 0.9) + (cpu_percent * 0.1)
            
            # Aggiorna metriche memoria
            if machine_metrics.memory_usage_max < memory_mb:
                machine_metrics.memory_usage_max = memory_mb
                
            if machine_metrics.memory_usage_avg == 0.0:
                machine_metrics.memory_usage_avg = memory_mb
            else:
                machine_metrics.memory_usage_avg = (machine_metrics.memory_usage_avg * 0.9) + (memory_mb * 0.1)                
    
    def _finalize_mission_metrics(self, mission: MissionMetrics) -> None:
        """Calculate final derived metrics"""
        if not mission.robot_metrics:
            return
        
        # Calculate actual makespan
        actual_durations = []
        for robot_metrics in mission.robot_metrics.values():
            if robot_metrics.goal_reached:
                duration = robot_metrics.end_time - robot_metrics.start_time
                actual_durations.append(duration)
        
        if actual_durations:
            mission.makespan_actual = max(actual_durations)
        
        if self.system_metrics_history:
            recent_metrics = [m for m in self.system_metrics_history 
                            if m['timestamp'] >= mission.mission_start_time]
            
            if recent_metrics:
                cpu_values = [m['cpu_percent'] for m in recent_metrics]
                memory_values = [m['memory_mb'] for m in recent_metrics]
                
                mission.cpu_usage_avg = sum(cpu_values) / len(cpu_values)
                mission.cpu_usage_max = max(cpu_values)
                mission.memory_usage_avg = sum(memory_values) / len(memory_values)
                mission.peak_memory_mb = max(memory_values)
        
        # Fallback ai valori attuali se non ci sono dati storici
        if mission.cpu_usage_avg == 0.0:
            mission.cpu_usage_avg = psutil.cpu_percent()
            mission.cpu_usage_max = mission.cpu_usage_avg
        if mission.memory_usage_avg == 0.0:
            current_memory = self.process.memory_info().rss / 1024 / 1024
            mission.memory_usage_avg = current_memory
            mission.peak_memory_mb = current_memory
    def _update_algorithm_stats(self, mission: MissionMetrics) -> None:
        """Update aggregated algorithm statistics"""
        stats = self.algorithm_stats[mission.algorithm]
        
        stats['total_missions'] += 1
        if mission.mission_success_rate == 1.0:
            stats['successful_missions'] += 1
        
        # Update running averages
        n = stats['total_missions']
        stats['avg_planning_time'] = ((stats['avg_planning_time'] * (n-1)) + mission.planning_time) / n
        stats['avg_mission_duration'] = ((stats['avg_mission_duration'] * (n-1)) + mission.mission_duration) / n
        stats['avg_success_rate'] = ((stats['avg_success_rate'] * (n-1)) + mission.mission_success_rate) / n
    
    def _export_mission_data(self, mission: MissionMetrics) -> None:
        """Export individual mission data"""

        filename = f"mission_{mission.mission_id}_{mission.algorithm}_{int(time.time())}.json"
        output_path = os.path.join(self.output_dir, filename)

        
        # Convert to serializable format
        mission_data = {
            'mission_info': {
                'mission_id': mission.mission_id,
                'algorithm': mission.algorithm,
                'scenario_type': mission.scenario_type,
                'num_robots': mission.num_robots,
                'num_nodes': mission.num_nodes,
                'timestamp': mission.mission_start_time
            },
            'planning_metrics': {
                'planning_time': mission.planning_time,
                'planning_success': mission.planning_success,
                'nodes_expanded': mission.nodes_expanded,
                'conflicts_resolved': mission.conflicts_resolved,
                'makespan_planned': mission.makespan_planned,
                'sum_of_costs_planned': mission.sum_of_costs_planned,
                'total_wait_actions_planned': mission.total_wait_actions_planned
            },
            'execution_metrics': {
                'mission_duration': mission.mission_duration,
                'makespan_actual': mission.makespan_actual,
                'robots_reached_goal': mission.robots_reached_goal,
                'mission_success_rate': mission.mission_success_rate,
            },
            'machine_metrics': {
                machine_id: {
                    'machine_id': mm.machine_id,
                    'cpu_usage_avg': mm.cpu_usage_avg,
                    'cpu_usage_max': mm.cpu_usage_max,
                    'memory_usage_avg': mm.memory_usage_avg,
                    'memory_usage_max': mm.memory_usage_max,
                    'active_robots': mm.active_robots,
                    'num_robots': len(mm.active_robots)
                } for machine_id, mm in mission.machine_metrics.items()
            },
            'robot_metrics': {
                robot_id: {
                    'planned_path_length': rm.planned_path_length,
                    'goal_reached': rm.goal_reached,
                    'execution_time': rm.end_time - rm.start_time if rm.goal_reached else None,
                    'avg_velocity': rm.avg_velocity,
                    'total_distance': rm.total_distance,
                } for robot_id, rm in mission.robot_metrics.items()
            }
        }   
        
        try:
            with open(output_path, 'w') as f:
                json.dump(mission_data, f, indent=2)
            
            if self.logger:
                self.logger.info(f"|METRICS| Exported mission data to {output_path}")
        except Exception as e:
            if self.logger:
                self.logger.error(f"|METRICS| Failed to export mission data: {str(e)}")
    def export_aggregate_statistics(self, filename: str) -> None:
        """Export aggregate statistics across all completed missions"""
        aggregate_data = {
            'export_timestamp': time.time(),
            'algorithm_statistics': dict(self.algorithm_stats),
            'completed_missions_count': len(self.completed_missions),
            'active_missions_count': len(self.active_missions)
        }
        
        # Add detailed analysis
        if self.completed_missions:
            aggregate_data['comparative_analysis'] = self._generate_comparative_analysis()
        
        try:
            with open(filename, 'w') as f:
                json.dump(aggregate_data, f, indent=2)
            
            if self.logger:
                self.logger.info(f"|METRICS| Exported aggregate statistics to {filename}")
        except Exception as e:
            if self.logger:
                self.logger.error(f"|METRICS| Failed to export aggregate statistics: {str(e)}")
    
    def _generate_comparative_analysis(self) -> Dict[str, Any]:
        """Generate comparative analysis across algorithms"""
        analysis = {}
        
        # Group missions by algorithm
        by_algorithm = defaultdict(list)
        for mission in self.completed_missions:
            by_algorithm[mission.algorithm].append(mission)
        
        for algorithm, missions in by_algorithm.items():
            if not missions:
                continue
            
            planning_times = [m.planning_time for m in missions]
            mission_durations = [m.mission_duration for m in missions]
            success_rates = [m.mission_success_rate for m in missions]
                        
            analysis[algorithm] = {
                'mission_count': len(missions),
                'planning_time_stats': {
                    'mean': statistics.mean(planning_times),
                    'median': statistics.median(planning_times),
                    'std_dev': statistics.stdev(planning_times) if len(planning_times) > 1 else 0
                },
                'mission_duration_stats': {
                    'mean': statistics.mean(mission_durations),
                    'median': statistics.median(mission_durations),
                    'std_dev': statistics.stdev(mission_durations) if len(mission_durations) > 1 else 0
                },
                'success_rate_stats': {
                    'mean': statistics.mean(success_rates),
                    'successful_missions': sum(1 for sr in success_rates if sr == 1.0),
                    'total_missions': len(success_rates)
                },
            }
        
        return analysis
    
    def get_active_mission_status(self) -> Dict[str, Dict]:
        """Get status of currently active missions"""
        with self.lock:
            status = {}
            for mission_id, mission in self.active_missions.items():
                status[mission_id] = {
                    'algorithm': mission.algorithm,
                    'num_robots': mission.num_robots,
                    'robots_reached_goal': mission.robots_reached_goal,
                    'elapsed_time': time.time() - mission.mission_start_time,
                    'planning_success': mission.planning_success
                }
        return status