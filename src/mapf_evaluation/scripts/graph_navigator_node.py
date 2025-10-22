#!/usr/bin/env python3
from functools import partial
import json
import os
import random
import threading
import time
import math
from typing import Dict, List

import psutil
import rclpy
import socket

from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from nav2_msgs.action import FollowWaypoints
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient


from get_graph import load_graph
from utils.mapf_planner import MAPFPlanner
from robot_states import RobotState, RobotManager
from utils.path_executor import PathExecutor
from utils.goal_selector import GoalSelector, PrefixedGoalStrategy, RandomGoalStrategy, FarthestGoalStrategy, EquidistantGoalStrategy
from utils.metrics_collector import MAPFMetricsCollector, MetricsEvent



class GraphNavigator(Node):
    def __init__(self):
        
        super().__init__('graph_navigator')
        
        self.planning_callback_group = MutuallyExclusiveCallbackGroup()
        self.navigation_callback_group = MutuallyExclusiveCallbackGroup()
        
        # Initialize parameters
        self.declare_parameters(namespace='',
                               parameters=[
                                   ('robot_names', rclpy.Parameter.Type.STRING_ARRAY),
                                   ('graph_file', ''),
                                   ('initial_poses_file', ''),
                                   ('algorithm', 'astar'),
                                   ('max_planning_attempts', 3),
                                   ('replanning_interval', 5.0),
                                   ('velocity_estimation_window', 10),
                                   ('wait_time_per_step', 7.0), 
                                   ('accept_additional_robots', True),
                                   ('min_num_robots_for_planning', 6),
                                   ('collect_metrics', True),
                                   ('world_path', 'warehouse'),
                                   ('goals_file', ''),
                               ])

        self.robot_names = self.get_parameter('robot_names').get_parameter_value().string_array_value
        self.max_planning_attempts = self.get_parameter('max_planning_attempts').value
        self.replanning_interval = self.get_parameter('replanning_interval').value
        self.velocity_window = self.get_parameter('velocity_estimation_window').value
        self.wait_time_per_step = self.get_parameter('wait_time_per_step').value 
        self.min_num_robots_for_planning = self.get_parameter('min_num_robots_for_planning').value
        self.collect_metrics = self.get_parameter('collect_metrics').value
        self.scenario_type = self.get_parameter('world_path').value
        self.goals_file = self.get_parameter('goals_file').value
        
        
        # Parametri multi-macchina
        self.accept_additional_robots = self.get_parameter('accept_additional_robots').value
        
        # IMPORTANTE: Gestione robot locali vs totali
        self.local_robot_names = list(self.robot_names)  # Robot locali
        self.all_robot_names = list(self.robot_names)    # Tutti i robot (locali + remoti)
        self.external_robots = []                        # Solo robot esterni
        self.current_positions: Dict[str, int] = {}
        self.goals: Dict[str, int] = {}
        
        self.robot_manager = RobotManager(
            self,
            local_robot_names=self.local_robot_names,
            external_robots=self.external_robots,
        )
        
       
        # Load initial poses and graph
        # self.load_initial_poses()
        _, self.graph = load_graph(self.get_parameter('graph_file').value)
        self.nodes_by_id = {node.id: node for node in self.graph.values()}
        
        
         # Inizializzazione robot manager
        self.robot_manager.load_initial_poses(self.get_parameter('initial_poses_file').value)
        self.robot_manager.setup_robot_interfaces(self.local_robot_names)
        self.robot_manager.setup_robot_states(self.local_robot_names)
        
        self.mapf_planner = MAPFPlanner(
            self.graph, 
            logger=self.get_logger(),
            algorithm=self.get_parameter('algorithm').value,
        )

        # Subscriptions and timers
        self.setup_subscriptions()
        
        if self.accept_additional_robots:
            self.setup_multi_machine_communication()
        
        self.planning_lock = threading.Lock()
        self.is_planning = False
        self.last_planning_time = 0.0
       
        self.current_paths = {robot: [] for robot in self.all_robot_names}
        self.current_time = 0
        self.initial_pose_timers = {}
        
        # Timer solo per robot locali inizialmente
        # self.create_timer(1.0, self.publish_initial_poses)
        self.create_timer(1.0, self.robot_manager.publish_initial_poses)
      
        self.create_timer(
            self.replanning_interval, 
            self.coordinated_planning_timer,
            callback_group=self.planning_callback_group
        )
        
        
        
        if self.collect_metrics:
            self.metrics = MAPFMetricsCollector(logger=self.get_logger())
        else:
            self.metrics = None
                    
        self.current_mission_id = None
        self.mission_counter = 0
        
        self.path_executor = PathExecutor(
            node=self,
            nav_clients=self.robot_manager.nav_clients,
            robot_states=self.robot_manager.robot_states,
            local_robot_names=self.local_robot_names,
            nodes_by_id=self.nodes_by_id,
            wait_time_per_step=self.wait_time_per_step,
        )
        
        self.machine_id = socket.gethostname()
        # Setup metrics collector for local machine
        if self.collect_metrics:
            self.local_metrics_timer = self.create_timer(2.0, self.collect_local_machine_metrics)
        
        self.create_timer(0.5, self.path_executor.check_wait_conditions) 
        self.create_timer(30.0, lambda: self.get_logger().info(self.get_system_status()))
           
    def setup_multi_machine_communication(self):
        """Setup comunicazione per robot multi-macchina"""
        self.robot_registration_sub = self.create_subscription(
            String,
            '/graph_navigator_node/register_robots',
            self.handle_robot_registration,
            10
        )
        
        self.coordination_pub = self.create_publisher(
            String,
            '/graph_navigator_node/coordination',
            10
        )
        
        self.get_logger().info("Multi-machine communication setup completed")
             
    def handle_robot_registration(self, msg):
        """Gestisce registrazione di robot esterni"""
        try:
            data = json.loads(msg.data)
            
            if data.get('action') == 'register_additional_robots':
                new_robots = data.get('robots', [])
                robot_poses = data.get('poses', {})
                
                # self.get_logger().info(f"Received registration request for robots: {new_robots}")

                successfully_added = []
                for robot_name in new_robots:
                    if robot_name not in self.all_robot_names:
                        self.robot_manager.add_external_robot(robot_name, robot_poses.get(robot_name))
                        successfully_added.append(robot_name)
                        self.all_robot_names.append(robot_name)
                    else:
                        self.get_logger().warn(f"Cannot add robot {robot_name}: already exists")
                
                if successfully_added:
                    self.get_logger().info(f"Successfully registered external robots: {successfully_added}")
                    self.get_logger().info(f"Total robots now: {len(self.all_robot_names)} (Local: {len(self.local_robot_names)}, External: {len(self.external_robots)})")
                    
                    # Invia conferma di registrazione
                    response = {
                        "action": "registration_confirmed",
                        "registered_robots": successfully_added,
                        "total_robots": len(self.all_robot_names),
                        "timestamp": time.time()
                    }
                    response_msg = String()
                    response_msg.data = json.dumps(response)
                    
                    # Pubblica più volte per assicurarsi che arrivi
                    for _ in range(3):
                        self.coordination_pub.publish(response_msg)
                        time.sleep(0.1)
                    
                    self.get_logger().info(f"Registration confirmation sent: {json.dumps(response)}")
                else:
                    self.get_logger().warn("No robots were successfully registered")
                
        except Exception as e:
            self.get_logger().error(f"Error handling robot registration: {str(e)}")
            
    def handle_state_feedback(self, msg):
        """Gestisce aggiornamenti di stato dai robot esterni"""
        try:
            data = json.loads(msg.data)
            robot = data.get("robot")
            state_str = data.get("state")
            segment_index = data.get("segment_index", 0)

            if robot not in self.robot_manager.robot_states:
                self.get_logger().warn(f"Feedback da robot sconosciuto: {robot}")
                return

            if not hasattr(RobotState, state_str):
                self.get_logger().warn(f"Stato sconosciuto ricevuto: {state_str}")
                return

            self.robot_manager.robot_states[robot]['state'] = RobotState[state_str]
            self.robot_manager.robot_states[robot]['current_segment_index'] = segment_index

            self.get_logger().info(
                f"Stato aggiornato per {robot}: {state_str} (segmento {segment_index})"
            )

        except Exception as e:
            self.get_logger().error(f"Errore nel gestire feedback di stato: {str(e)}")

    
    def setup_subscriptions(self):
        """Setup AMCL pose subscriptions with proper QoS"""
        for robot in self.local_robot_names:
            topic_name = f'/{robot}/amcl_pose'
            self.create_subscription(
                PoseWithCovarianceStamped,
                topic_name,
                partial(self.robot_manager.pose_callback, robot_name=robot),
                10
            )
            self.get_logger().info(f"Subscribed to {topic_name}")
        
        self.state_feedback_sub = self.create_subscription(
            String,
            '/graph_navigator_node/state_feedback',
            self.handle_state_feedback,
            10
        )
        
        self.metrics_feedback_sub = self.create_subscription(
            String,
            '/graph_navigator_node/metrics_feedback',
            self.handle_metrics_feedback,
            10
        )
            
    def coordinated_planning_timer(self):
        """Timer per il planning coordinato"""
        
        # self.get_logger().info("Coordinated planning timer called")
        # self.get_logger().info(f"Planning status: {self.is_planning}")
                
        if self.is_planning:
            return
        
        # Controlla se tutti i robot (locali + esterni) sono pronti
        ready_for_planning = True
        
        for robot_name, state in self.robot_manager.robot_states.items():
            if state['state'] not in [RobotState.READY, RobotState.REACHED_TARGET, RobotState.FAILED]:
                
                ready_for_planning = False
                break
        
        if ready_for_planning:
            self.coordinated_planning()
    
    def coordinated_planning(self):
        """Coordinate path planning for all robots using MAPF"""
        with self.planning_lock:
            if self.is_planning:
                return
            self.is_planning = True
        
        try:
            # Filtra robot attivi (locali + esterni)
            active_robots = {
                robot: state for robot, state in self.robot_manager.robot_states.items()
                if state['state'] != RobotState.FAILED and state['current_position'] is not None
            }
            
            if len(active_robots) < self.min_num_robots_for_planning:
                self.get_logger().info("Not enough active robots for coordinated planning")
                self.get_logger().info(f"Active robots: {active_robots.keys()}, required: {self.min_num_robots_for_planning}")
                return
            
            # Trova posizioni correnti per tutti i robot
        
            for robot_name, state in active_robots.items():
                self.current_positions[robot_name] = self.find_current_node(robot_name)

            # Genera goals per tutti i robot
            goals_file = self.get_parameter('goals_file').value
            if not os.path.isfile(goals_file):
                self.get_logger().error(f"Goals file {goals_file} does not exist")
                self.get_logger().info("Falling back to random goal selection")
                self.goal_selector = GoalSelector(RandomGoalStrategy())
                self.goals = self.goal_selector.select_goals(self.robot_manager, active_robots, self.current_positions, self.nodes_by_id)
            else:
                self.goal_selector = GoalSelector(PrefixedGoalStrategy(goals_file))
                self.goals = self.goal_selector.select_goals(self.robot_manager, active_robots, self.current_positions, self.nodes_by_id)

            self.get_logger().info(f"Current positions: {self.current_positions}")
            self.get_logger().info(f"Goals: {self.goals}")

            if self.current_positions == self.goals:
                self.get_logger().info("All robots are already at their goals. No planning needed.")
                return
                        
            scenario_info = {
                'type': self.scenario_type,
                'num_active_robots': len(active_robots),
                'num_nodes': len(self.graph),
                'timestamp': time.time()
            }
            
            if self.metrics:
                self.mission_counter += 1
                self.current_mission_id = f"mission_{self.mission_counter}_{int(time.time())}"
                
                self.metrics.start_mission(
                    mission_id=self.current_mission_id,
                    algorithm=self.get_parameter('algorithm').value,
                    scenario_type=self.scenario_type,
                    robot_list=list(active_robots.keys()),
                    num_nodes=len(self.graph)
                )

            self.get_logger().info(f"Planning paths from {self.current_positions} to {self.goals}")

            # Planning MAPF
            paths = None
            planning_start_time = time.time()
            for attempt in range(self.max_planning_attempts):
                try:
                    paths = self.mapf_planner.plan_paths(self.current_positions, self.goals, scenario_info=scenario_info)
                    if paths:
                        break
                    else:
                        self.get_logger().warn(f"Planning attempt {attempt + 1} failed")
                        time.sleep(0.1)
                except Exception as e:
                    self.get_logger().error(f"Planning attempt {attempt + 1} exception: {str(e)}")
            planning_time = time.time() - planning_start_time
            
            if self.metrics:
                nodes_expanded = getattr(self.mapf_planner.strategy, 'nodes_expanded', 0)
                conflicts_resolved = getattr(self.mapf_planner.strategy, 'conflicts_found', 0);
                
                self.metrics.record_planning_phase(
                    mission_id=self.current_mission_id,
                    planning_time=planning_time,
                    success=paths is not None,
                    paths=paths,
                    nodes_expanded=nodes_expanded,
                    conflicts_resolved=conflicts_resolved
                )
                
                
            if paths:
                for robot_name, path in paths.items():
                    self.get_logger().info(f"Path for {robot_name}: {path}\n")
                self.execute_path(active_robots.keys(), paths)
            else:
                if self.metrics:
                    self.metrics.record_mission_failure(
                        self.current_mission_id, "No valid paths found"
                    )
                raise RuntimeError("No valid paths found")
                
        except Exception as e:
            if self.metrics and self.current_mission_id:
                self.metrics.record_mission_failure(
                    self.current_mission_id, str(e)
                )
            self.get_logger().error(f"Planning failed: {str(e)}")
        finally:
            with self.planning_lock:
                self.is_planning = False
                
            
    def execute_path(self, robots, paths):
        """Esegue i percorsi coordinati - solo per robot locali"""
        start_time = time.time()
        
        for robot_name in robots:
            if robot_name not in paths:
                continue
                
            path = paths[robot_name]
            state = self.robot_manager.robot_states[robot_name]
            
            segments, wait_points, wait_durations = self.path_executor.process_path_with_waits(path)
            
            state['current_mission_id'] = self.current_mission_id
            state['state'] = RobotState.NAVIGATING
            state['path_start_time'] = start_time
            state['planning_attempts'] = 0
            state['current_segment_index'] = 0
            state['segments'] = segments
            state['wait_nodes'] = wait_points
            state['wait_durations'] = wait_durations
            state['total_segments'] = len(segments)
            
            self.get_logger().info(f"{robot_name} - Original path: {path}")
            self.get_logger().info(f"{robot_name} - Segments: {segments}")
            self.get_logger().info(f"{robot_name} - Wait points: {wait_points}")
            self.get_logger().info(f"{robot_name} - Wait durations: {wait_durations}")
            
            # Invia waypoints solo per robot locali
            if robot_name in self.local_robot_names:
                self.path_executor.send_next_segment(robot_name)
            else:
                # Per robot esterni, pubblica il path su un topic di coordinamento
                self.publish_external_robot_path(robot_name, segments, wait_points, wait_durations)


    def handle_metrics_feedback(self, msg):
        """Handle metrics updates from external robots"""
        try:
            data = json.loads(msg.data)
            
            if data.get("action") == "machine_metrics_update": 
                # self.get_logger().info(f"Received machine metrics update: {data}")
                if self.collect_metrics:
                    self.metrics.update_machine_system_metrics(
                        data["mission_id"],
                        data["machine_id"], 
                        data["robot_names"],
                        data["cpu_percent"],
                        data["memory_mb"]
                    )
                
            
            elif data.get("action") == "metrics_update":        
                mission_id = data.get("mission_id")
                robot_id = data.get("robot_id")
                event_type = data.get("event_type")
                metrics_data = data.get("data", {})
                
                if not self.metrics or mission_id != self.current_mission_id:
                    return
                
                # self.get_logger().info(f"Received metrics update: {robot_id} - {event_type}")
                # self.get_logger().info(f"Event type: {event_type}, Metrics event: {MetricsEvent.NAVIGATION_PROGRESS}, Equals: {event_type == MetricsEvent.NAVIGATION_PROGRESS}")
                # # Handle different types of metrics updates
                if event_type == MetricsEvent.MISSION_START.value:
                    # Robot started mission - metrics already initialized
                    pass

                elif event_type == MetricsEvent.NAVIGATION_PROGRESS.value:
                    # Update real-time execution metrics
                    # self.get_logger().info(f"Navigation progress from {robot_id}: {metrics_data}")
                    velocity = metrics_data.get("velocity", 0.0)
                    current_waypoint = metrics_data.get("current_waypoint", 0)
                    
                    self.metrics.update_robot_execution(
                        mission_id=mission_id,
                        robot_id=robot_id,
                        current_position=current_waypoint,  # Using waypoint index as position
                        velocity=velocity
                    )

                elif event_type == MetricsEvent.NAVIGATION_FAILURE.value:
                    # Record navigation failure
                    self.metrics.update_robot_execution(
                        mission_id=mission_id,
                        robot_id=robot_id,
                        current_position=None,
                        navigation_failure=True
                    )

                elif event_type == MetricsEvent.WAIT_START.value:
                    # Log wait event (could extend metrics to track wait times)
                    wait_node = metrics_data.get("wait_node")
                    wait_duration = metrics_data.get("wait_duration", 0.0)
                    self.get_logger().info(f"Robot {robot_id} started waiting at node {wait_node} for {wait_duration}s")
                elif event_type == MetricsEvent.GOAL_REACHED.value:
                    
                    self.get_logger().info(f"Robot {robot_id} reached its goal")
                    # Robot reached final goal
                    total_distance = metrics_data.get("total_distance", 0.0)
                    average_velocity = metrics_data.get("average_velocity", 0.0)
                    
                    self.metrics.record_robot_goal_reached(
                        mission_id=mission_id,
                        robot_id=robot_id,
                        average_velocity=average_velocity,
                        total_distance=total_distance
                    )

                elif event_type == MetricsEvent.MISSION_FAILED.value:
                    # Robot failed to complete mission
                    reason = metrics_data.get("reason", "unknown")
                    self.get_logger().warn(f"External robot {robot_id} mission failed: {reason}")
                    # The mission failure will be handled by the overall coordination logic
                    
                else:
                    self.get_logger().warn(f"Unknown metrics event type received: {event_type}")
            else:
                self.get_logger().warn(f"Unknown metrics update received: {data}")
                self.get_logger().warn(f"Unknown action: {data.get('action')}")
                
        except Exception as e:
            self.get_logger().error(f"Error handling metrics feedback: {str(e)}")

    def publish_external_robot_path(self, robot_name, segments, wait_points, wait_durations):
        """Pubblica il path per un robot esterno"""
        path_data = {
            "action": "execute_path",
            "robot": robot_name,
            "segments": segments,
            "wait_points": wait_points,
            "wait_durations": wait_durations,  # Dictionary with node_id -> duration mapping
            "mission_id": self.current_mission_id, 
            "timestamp": time.time()
        }
        
        msg = String()
        msg.data = json.dumps(path_data)
        self.coordination_pub.publish(msg)
        
        self.get_logger().info(f"Published path for external robot {robot_name} (mission: {self.current_mission_id})")
        self.get_logger().info(f"Wait durations: {wait_durations}")
    def find_current_node(self, robot: str) -> int:
        """
        Find the current node of a robot in the graph.

        Args:
            robot (str): The name of the robot.

        Returns:
            int: The ID of the current node of the robot.
        """
        state = self.robot_manager.robot_states[robot]
        # self.get_logger().info(f"Finding current node for {robot}, state: { state.get('state')}, target: {state.get('current_target')}, position: {state.get('current_position')}")
        if state.get('state') == RobotState.REACHED_TARGET and self.goals.get(robot) is not None:
            return self.goals[robot]

        # If no ongoing path, find nearest node
        count = 0
        while not state['current_position'] and count < 5:
            self.get_logger().info(f"Waiting for current position of {robot}")
            time.sleep(0.1)  # Wait for position to be updated
            count += 1
        
        if not state['current_position']:
            # Fallback
            return list(self.graph.keys())[0]

        x = state['current_position'].position.x
        y = state['current_position'].position.y
        return min(self.graph.values(), key=lambda node: math.hypot(x - node.x, y - node.y)).id


    def collect_local_machine_metrics(self):
        """Raccoglie metriche per la macchina locale"""
        if not hasattr(self, 'current_mission_id') or not self.current_mission_id:
            return
            
        try:
            cpu_percent = psutil.cpu_percent(interval=None)
            process = psutil.Process()
            memory_mb = process.memory_info().rss / 1024 / 1024
            
        
            
            if self.collect_metrics:
                self.metrics.update_machine_system_metrics(
                    self.current_mission_id,
                    self.machine_id,
                    self.local_robot_names,
                    cpu_percent,
                    memory_mb
                )
        except Exception as e:
            self.get_logger().warn(f"Error collecting local machine metrics: {e}")
    def get_system_status(self):
        """Ritorna lo stato del sistema per debugging"""
        status = {
            'robots': str(self.robot_manager),
            'total_robots': len(self.all_robot_names),
            'is_planning': self.is_planning,
            'wait_time_per_step': self.wait_time_per_step,
        }
        return  json.dumps(status, indent=2, default=str)

        
    


def main(args=None):
    rclpy.init(args=args)
    navigator = GraphNavigator()
    
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(navigator)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        navigator.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()