#!/usr/bin/env python3
from enum import Enum
from functools import partial
import json
import random
import threading
import time
import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient



class RobotState(Enum):
    INITIALIZING = "initializing"
    READY = "ready"
    NAVIGATING = "navigating"
    REACHED_TARGET = "reached_target"
    FAILED = "failed"
    WAITING = "waiting"
    
class RobotManager:
    def __init__(self, node, local_robot_names, external_robots):
        self.node = node
        self.local_robot_names = local_robot_names
        self.external_robots = external_robots
        
        self.nav_clients = {}
        self.initial_pose_publishers = {}
        self.robot_states = {}
        self.initial_poses = {}

    def setup_robot_interfaces(self, robot_list):
        """Setup action clients e publishers per una lista di robot"""
        for robot in robot_list:
            if robot not in self.nav_clients:
                self.nav_clients[robot] = ActionClient(
                    self.node, FollowWaypoints, f'/{robot}/follow_waypoints',
                    callback_group=self.node.navigation_callback_group
                )
            
            if robot not in self.initial_pose_publishers:
                self.initial_pose_publishers[robot] = self.node.create_publisher(
                    PoseWithCovarianceStamped, f'/{robot}/initialpose', 10
                )

    def setup_robot_states(self, robot_list):
        """Setup stati per una lista di robot"""
        for robot in robot_list:
            if robot not in self.robot_states:
                self.robot_states[robot] = {
                    'state': RobotState.INITIALIZING,
                    'current_mission_id': None, # ID della missione corrente
                    'current_position': None,
                    'current_target': None,
                    'current_goal': None,
                    'last_update_time': time.time(),
                    'path_start_time': None,
                    'expected_arrival_time': None,
                    'planning_attempts': 0,
                    'collision_count': 0,
                    'wait_start_time': None,
                    'wait_duration': 0.0,  # Durata totale dell'attesa in secondi
                    'current_segment_index': 0,
                    'wait_nodes': [],
                    'wait_durations': {},  # Dizionario: nodo -> durata attesa in secondi
                    'segments': [],
                    'total_segments': 0,
                    'executed_path': [],  # Path effettivamente eseguito
                    'velocity_samples': [],  # Campioni di velocità
                    'last_position_for_distance': None,  # Ultima posizione per calcolo distanza
                    'waypoint_count': 0,  # Conta waypoints raggiunti
                    'is_external': robot in self.external_robots,
                }


    def load_initial_poses(self, poses_file):
        
        """Load initial poses from JSON file"""
        self.initial_poses = {}
        try:
            with open(poses_file, 'r') as f:
                poses = json.load(f)
                for robot in self.local_robot_names:
                    if robot in poses:
                        self.initial_poses[robot] = poses[robot][:3]
                    else:
                        self.node.get_logger().error(f"No initial pose for {robot} in config file")
                        self.initial_poses[robot] = (0.0, 0.0, 0.0)
        except Exception as e:
            self.node.get_logger().error(f"Error loading initial poses: {str(e)}")
            # Fallback: pose di default per tutti i robot locali
            for robot in self.local_robot_names:
                self.initial_poses[robot] = (0.0, 0.0, 0.0)

    def add_external_robot(self, robot_name, initial_pose_data=None):
        """Aggiunge un robot esterno al sistema"""
        if robot_name in self.external_robots:
            return
        
        # Aggiungi alle liste
        self.external_robots.append(robot_name)
        
        # Setup solo subscription per pose
        topic_name = f'/{robot_name}/amcl_pose'
        self.node.create_subscription(
            PoseWithCovarianceStamped,
            topic_name,
            partial(self.pose_callback, robot_name=robot_name),
            10
        )
        
        # Setup stato del robot
        self.setup_robot_states([robot_name])
        
        # Processare la pose iniziale dai dati di registrazione
        if initial_pose_data:
            x = initial_pose_data.get('x', 0.0)
            y = initial_pose_data.get('y', 0.0)
            qz = initial_pose_data.get('qz', 0.0)
            qw = initial_pose_data.get('qw', 1.0)
            # Calcola yaw dai quaternioni
            yaw = math.atan2(2 * (qw * qz), 1 - 2 * (qz * qz))
            self.initial_poses[robot_name] = (x, y, yaw)
            
            self.node.get_logger().info(f"Set initial pose for {robot_name}: ({x:.2f}, {y:.2f}, {yaw:.2f})")
        
        else:
            self.node.get_logger().warn(f"Could not load initial pose for {robot_name}. Using default (0, 0, 0)")
            self.initial_poses[robot_name] = (0.0, 0.0, 0.0)
        
        # Setup publisher per initial pose del robot esterno
        self.initial_pose_publishers[robot_name] = self.node.create_publisher(
            PoseWithCovarianceStamped, f'/{robot_name}/initialpose', 10
        )
        
        
        # Pubblica la pose iniziale per il robot esterno alcune volte
        def publish_external_initial_pose():
            for _ in range(3):  # Pubblica 3 volte
                self.publish_initial_pose_for_robot(robot_name)
                time.sleep(0.5)
        
        # Avvia timer per pubblicare pose iniziale
        timer = threading.Timer(1.0, publish_external_initial_pose)
        timer.start()
        
        self.node.get_logger().info(f"Added external robot: {robot_name}")


    def publish_initial_poses(self):
        """Publish initial poses solo per robot locali"""
        for robot in self.local_robot_names:
            state = self.robot_states.get(robot)
            if not state or state['state'] != RobotState.INITIALIZING:
                continue
            
            if robot not in self.initial_poses:
                self.node.get_logger().error(f"No initial pose configured for {robot}")
                continue
            
            self.publish_initial_pose_for_robot(robot)
    
    def publish_initial_pose_for_robot(self, robot_name):
        """Pubblica la pose iniziale per un robot specifico"""
        if robot_name not in self.initial_poses or robot_name not in self.initial_pose_publishers:
            return
            
        x, y, yaw = self.initial_poses[robot_name]
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw/2)
        msg.pose.pose.orientation.w = math.cos(yaw/2)
        
        # Covariance standard
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.068
        
        self.initial_pose_publishers[robot_name].publish(msg)

    def get_robot_states(self):
        return self.robot_states

    def pose_callback(self, msg, robot_name):
        if msg.pose is None or msg.pose.pose is None:
            self.node.get_logger().warn(f"Received invalid pose for {robot_name}")
            return
        
        current_time = time.time()
        state = self.robot_states.get(robot_name)
        if not state:
            return
        
        pos = msg.pose.pose.position
        prev_position = state['current_position']
        state['current_position'] = msg.pose.pose
        state['last_update_time'] = current_time
        
        # CALCOLO DISTANZA E VELOCITÀ
        if state['last_position_for_distance'] is not None:
            # Calcola distanza percorsa
            dx = pos.x - state['last_position_for_distance'][0]
            dy = pos.y - state['last_position_for_distance'][1]
            distance = math.sqrt(dx*dx + dy*dy)
            
            # Solo se il robot si è mosso significativamente
            if distance > 0.05:  # Soglia 5cm
                state['last_position_for_distance'] = (pos.x, pos.y)
                
                # Calcola velocità
                if len(state['velocity_samples']) > 0:
                    dt = current_time - state['velocity_samples'][-1]['time']
                    if dt > 0:
                        velocity = distance / dt
                        # Filtra velocità irrealistiche
                        if 0.0 <= velocity <= 5.0:
                            state['velocity_samples'].append({
                                'velocity': velocity,
                                'time': current_time
                            })
                            # Mantieni solo gli ultimi 100 campioni
                            if len(state['velocity_samples']) > 100:
                                state['velocity_samples'] = state['velocity_samples'][-100:]
                else:
                    state['velocity_samples'].append({
                        'velocity': 0.0,
                        'time': current_time
                    })
                
                # Aggiungi al path eseguito
                state['executed_path'].append((pos.x, pos.y, current_time))
                state['waypoint_count'] += 1
        else:
            state['last_position_for_distance'] = (pos.x, pos.y)
            state['velocity_samples'].append({'velocity': 0.0, 'time': current_time})
        
        if state['state'] == RobotState.INITIALIZING and prev_position is None:
            state['state'] = RobotState.READY
            self.node.get_logger().info(f"{robot_name} is now ready at ({pos.x:.2f}, {pos.y:.2f})")  
        
        # Resto del codice originale per metrics update...
        if (self.node.metrics and state['current_mission_id'] and
            state['state'] == RobotState.NAVIGATING):
            
            # Calculate velocity (usa la media degli ultimi campioni)
            velocity = 0.0
            if state['velocity_samples']:
                recent_samples = state['velocity_samples'][-10:]  # Ultimi 10 campioni
                velocity = sum(s['velocity'] for s in recent_samples) / len(recent_samples)
            
            self.node.metrics.update_robot_execution(
                mission_id=state['current_mission_id'],
                robot_id=robot_name,
                current_position=pos,
                velocity=velocity,
            )
            
    def __str__(self):
        return '\n'.join(f"{robot}: {state['state']}" for robot, state in self.robot_states.items())

