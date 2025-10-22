#!/usr/bin/env python3

import json
import time
from unittest import result
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import FollowWaypoints
from functools import partial
import math
import tf_transformations
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from robot_states import RobotState

class PathExecutor:
    def __init__(self, node, nav_clients, robot_states, local_robot_names, nodes_by_id, wait_time_per_step):
        self.node = node
        self.nav_clients = nav_clients
        self.robot_states = robot_states
        self.local_robot_names = local_robot_names
        self.nodes_by_id = nodes_by_id
        self.wait_time_per_step = wait_time_per_step

        # Timeouts and retry settings
        self.navigation_timeout = 30.0
        self.max_retries_per_segment = 3

        # Internal state trackers
        self.last_feedback_time = {}
        self.segment_start_times = {}
        self.retry_counts = {}

        # Active goal handles for canceling individual goals
        self.active_goal_handles = {}
        
        # Per-waypoint tracking (used for per-node timers)
        self.last_waypoint_index = {}   # robot_name -> last seen waypoint index
        self.waypoint_start_times = {}  # robot_name -> timestamp when current waypoint timer started

    def send_next_segment(self, robot_name):
        """Invia il prossimo segmento di waypoints al robot (solo locali)"""
        if robot_name not in self.local_robot_names:
            return
            
        state = self.robot_states[robot_name]
        
        if state['current_segment_index'] >= state['total_segments']:
            state['state'] = RobotState.REACHED_TARGET
            self.node.get_logger().info(f"|PATH_EXECUTOR| {robot_name} completed all segments")
            return
        
        current_segment = state['segments'][state['current_segment_index']]
        
        if not current_segment:
            state['current_segment_index'] += 1
            self.send_next_segment(robot_name)
            return
        
        waypoints = self.create_waypoints_from_path(current_segment)
        state['current_target'] = current_segment[-1]
        
        self.segment_start_times[robot_name] = time.time()
        self.last_feedback_time[robot_name] = time.time()
        # Initialize per-waypoint tracking for this navigation
        self.last_waypoint_index[robot_name] = 0
        self.waypoint_start_times[robot_name] = time.time()
        # Log invio segmento
        self.node.get_logger().info(
            f"|PATH_EXECUTOR| [NAV] Sending segment {state['current_segment_index']+1}/{state['total_segments']} "
            f"to {robot_name} with {len(waypoints)} waypoints (attempt {self.retry_counts.get(robot_name, 0) + 1})"
        )

        goal_msg = FollowWaypoints.Goal()
        goal_msg.poses = waypoints
        
        self.nav_clients[robot_name].wait_for_server()
        future = self.nav_clients[robot_name].send_goal_async(goal_msg, feedback_callback=partial(self.navigation_feedback_callback, robot_name=robot_name))
        future.add_done_callback(partial(self.goal_response_callback, robot=robot_name))
        
    def navigation_feedback_callback(self, feedback, robot_name):
        """Callback per monitorare il progresso della navigazione"""
        self.last_feedback_time[robot_name] = time.time()
        state = self.robot_states[robot_name]
        
        if hasattr(feedback.feedback, 'current_waypoint'):
            idx = feedback.feedback.current_waypoint
            state['waypoint_count'] = idx
            # If waypoint index advanced, reset per-node timer
            last_idx = self.last_waypoint_index.get(robot_name)
            if last_idx is None or idx != last_idx:
                self.last_waypoint_index[robot_name] = idx
                self.waypoint_start_times[robot_name] = time.time()


    def retry_navigation(self, robot_name, failure_reason):
        """Riprova la navigazione per un robot"""
        if robot_name not in self.retry_counts:
            self.retry_counts[robot_name] = 0
            
        self.retry_counts[robot_name] += 1
        state = self.robot_states[robot_name]
        
        if self.retry_counts[robot_name] >= self.max_retries_per_segment:
            self.node.get_logger().error(
                f"|PATH_EXECUTOR| [NAV] Max retries reached for {robot_name}. Marking as FAILED. Reason: {failure_reason}")
            state['state'] = RobotState.FAILED
            return
        
        self.node.get_logger().warn(
            f"|PATH_EXECUTOR| [NAV] Retrying navigation for {robot_name} (attempt {self.retry_counts[robot_name]}/{self.max_retries_per_segment})")
        
        time.sleep(1.0)
        state['state'] = RobotState.NAVIGATING
        self.send_next_segment(robot_name)
    
    def process_path_with_waits(self, path):
        """
        Processa un path identificando i punti di attesa con durate corrette.
        
        Se ci sono N nodi consecutivi uguali, l'attesa è di (N-1) * wait_time_per_step secondi.
        """
        if not path:
            return [], {}, {}
        
        wait_nodes = []
        wait_durations = {}  # nodo -> durata attesa in secondi
        
        i = 0
        while i < len(path):
            current_node = path[i]
            consecutive_count = 1
            
            # Conta quante volte consecutive appare lo stesso nodo
            while i + consecutive_count < len(path) and path[i + consecutive_count] == current_node:
                consecutive_count += 1
            
            # Se ci sono nodi duplicati consecutivi, c'è un'attesa
            if consecutive_count > 1:
                wait_nodes.append(current_node)
                wait_duration = (consecutive_count - 1) * self.wait_time_per_step
                wait_durations[current_node] = wait_duration
                
                self.node.get_logger().info(f"|PATH_EXECUTOR| Node {current_node}: {consecutive_count} consecutive occurrences -> wait {wait_duration:.1f}s")
            
            i += consecutive_count
        
        # Crea segmenti dividendo il path ai punti di attesa
        segments = self.split_path_at_wait_points(path, wait_nodes)
        
        return segments, wait_nodes, wait_durations

    def split_path_at_wait_points(self, path, wait_nodes):
        """Divide il percorso in segmenti separati dai nodi di attesa"""
        if not wait_nodes:
            return [path]
        
        segments = []
        current_segment = []
        i = 0
        
        while i < len(path):
            current_node = path[i]
            current_segment.append(current_node)
            
            # Se questo nodo è un punto di attesa e il prossimo nodo è lo stesso
            if (current_node in wait_nodes and 
                i + 1 < len(path) and 
                path[i + 1] == current_node):
                
                # Termina il segmento corrente
                if current_segment:
                    segments.append(current_segment)
                    current_segment = []
                
                # Salta tutti i nodi consecutivi uguali (rappresentano l'attesa)
                while i + 1 < len(path) and path[i + 1] == current_node:
                    i += 1
            
            i += 1
        
        # Aggiungi l'ultimo segmento se non è vuoto
        if current_segment:
            segments.append(current_segment)
        
        return segments
         
    def create_waypoints_from_path(self, path):
        """Crea waypoints ottimizzati da un path con orientamento più fluido"""
        if not path:
            return []
        
        waypoints = []
        for i, node_id in enumerate(path):
            node = self.nodes_by_id[node_id]
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.node.get_clock().now().to_msg()
            pose.pose.position.x = node.x
            pose.pose.position.y = node.y
            pose.pose.position.z = 0.0
            
            if i < len(path) - 1:
                next_node = self.nodes_by_id[path[i+1]]
                dx = next_node.x - node.x
                dy = next_node.y - node.y
                yaw = math.atan2(dy, dx)
                q = tf_transformations.quaternion_from_euler(0, 0, yaw)
                pose.pose.orientation.x = q[0]
                pose.pose.orientation.y = q[1]
                pose.pose.orientation.z = q[2]
                pose.pose.orientation.w = q[3]
            else:
                pose.pose.orientation.x = 0.0
                pose.pose.orientation.y = 0.0
                pose.pose.orientation.z = 0.0
                pose.pose.orientation.w = 1.0 

            waypoints.append(pose)

        return waypoints
   

    def goal_response_callback(self, future, robot):
        try:
            goal_handle = future.result()
            
            if not goal_handle.accepted:
                self.node.get_logger().error(f"|PATH_EXECUTOR| Goal for {robot} rejected!")
                self.robot_states[robot]['state'] = RobotState.FAILED
                # retry
                self.retry_navigation(robot, "Goal rejected")
                return

            self.active_goal_handles[robot] = goal_handle

            goal_handle.get_result_async().add_done_callback(
                partial(self.goal_result_callback, robot=robot)
            )
        except Exception as e:
            self.node.get_logger().error(f"|PATH_EXECUTOR| Goal response error for {robot}: {str(e)}")
            self.robot_states[robot]['state'] = RobotState.FAILED



    # Modifica il metodo goal_result_callback:
    def goal_result_callback(self, future, robot):
        """Handle navigation result for a segment - VERSIONE MODIFICATA"""
        try:
            result = future.result()
            state = self.robot_states[robot]
            if robot in self.retry_counts:
                self.retry_counts[robot] = 0

            if robot in self.segment_start_times:
                segment_duration = time.time() - self.segment_start_times[robot]
                self.node.get_logger().info(f"|PATH_EXECUTOR| [NAV] {robot} completed segment in {segment_duration:.1f}s")
                del self.segment_start_times[robot]

            if robot in self.last_feedback_time:
                del self.last_feedback_time[robot]
            
        
            if not result.result or (hasattr(result.result, 'result') and result.result.result != 1):
                failure_reason = f"Nav2 result code: {result.result.result if result.result else 'None'}"
                self.node.get_logger().warn(f"|PATH_EXECUTOR| [NAV] Navigation failed for {robot}: {failure_reason}")
                self.retry_navigation(robot, failure_reason)
                return
            
            if state['state'] == RobotState.FAILED:
                self.node.get_logger().error(f"|PATH_EXECUTOR| Goal for {robot} failed, retrying...")
                self.send_next_segment(robot)
                return
                
            if result.result:
                self.node.get_logger().info(
                    f"|PATH_EXECUTOR| {robot} reached segment {state['current_segment_index']+1} "
                )
                
                current_segment = state['segments'][state['current_segment_index']]
                last_node = current_segment[-1] if current_segment else None
                
                if last_node in state['wait_nodes']:
                    state['state'] = RobotState.WAITING
                    state['wait_start_time'] = time.time()
                    state['wait_duration'] = state['wait_durations'].get(last_node, 0.0)
                    self.node.get_logger().info(f"|PATH_EXECUTOR| {robot} reached wait node {last_node}, waiting for {state['wait_duration']:.1f}s")
                else:
                    state['current_segment_index'] += 1
                    if state['current_segment_index'] < state['total_segments']:
                        self.send_next_segment(robot)
                    else:
                        state['state'] = RobotState.REACHED_TARGET
            
                        if hasattr(self.node, 'metrics') and self.node.metrics:
                           
                            self.node.metrics.record_robot_goal_reached(
                                mission_id=self.node.current_mission_id,
                                robot_id=robot,
                                average_velocity=self.calculate_average_velocity(robot),
                                total_distance=(time.time() - self.robot_states[robot]['path_start_time']) * self.calculate_average_velocity(robot),
                            )
                        self.node.get_logger().info(
                            f"|PATH_EXECUTOR| {robot} completed all segments "
                        )

            else:
                state['state'] = RobotState.FAILED
                self.node.get_logger().warn(f"|PATH_EXECUTOR| {robot} navigation failed for segment {state['current_segment_index']+1}")
                
            if robot in self.active_goal_handles:
                del self.active_goal_handles[robot]
                
        except Exception as e:
            self.node.get_logger().error(f"|PATH_EXECUTOR| Goal result error for {robot}: {str(e)}")
            self.robot_states[robot]['state'] = RobotState.FAILED
            
    def calculate_average_velocity(self, robot_name):
        """Calcola la velocità media del robot"""
        state = self.robot_states.get(robot_name)
        if not state or not state.get('velocity_samples'):
            return 0.0
        
        velocities = [s['velocity'] for s in state['velocity_samples']]
        return sum(velocities) / len(state['velocity_samples'])
    
    
    def check_wait_conditions(self):
        """Controlla se i robot devono terminare l'attesa e passare al prossimo segmento"""
        current_time = time.time()
        
        for robot_name, state in self.robot_states.items():
            if state['state'] == RobotState.WAITING:
                if (state['wait_start_time'] and 
                    (current_time - state['wait_start_time']) >= state['wait_duration']):
                    
                    actual_waited = current_time - state['wait_start_time']
                    # Attesa completata
                    state['state'] = RobotState.NAVIGATING
                    state['wait_start_time'] = None
                    state['wait_duration'] = 0.0
                    state['current_segment_index'] += 1
                    
                   
                    self.node.get_logger().info(f"|PATH_EXECUTOR| {robot_name} completed wait (waited {actual_waited:.1f}s)")
                    
                    if state['current_segment_index'] < state['total_segments']:
                        # Solo per robot local
                        if robot_name in self.local_robot_names:
                            self.send_next_segment(robot_name)
                    else:
                        state['state'] = RobotState.REACHED_TARGET
                        self.node.get_logger().info(f"|PATH_EXECUTOR| {robot_name} completed all segments after waiting")


