#!/usr/bin/env python3

import math

import psutil
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
import json
import time
from get_graph import load_graph
import tf_transformations
from functools import partial
from robot_states import RobotState
from utils.metrics_collector import MetricsEvent
import socket




class ExternalPathExecutor(Node):
    def __init__(self, robot_name):
        super().__init__('external_path_executor')
        self.robot_name = robot_name
        self.client = ActionClient(self, FollowWaypoints, f'/{robot_name}/follow_waypoints')
        self.declare_parameter('graph_file', 'map.graph')

        _, self.graph = load_graph(self.get_parameter('graph_file').value)
        self.nodes_by_id = {node.id: node for node in self.graph.values()}

    
        self.robot_state = {
            'state': RobotState.INITIALIZING,
            'current_mission_id': None,
            'current_position': None,
            'current_target': None,
            'current_goal': None,
            'last_update_time': time.time(),
            'path_start_time': None,
            'expected_arrival_time': None,
            'planning_attempts': 0,
            'collision_count': 0,
            'wait_start_time': None,
            'wait_duration': 0.0,
            'current_segment_index': 0,
            'wait_nodes': [],
            'wait_durations': {},
            'segments': [],
            'total_segments': 0,
            'executed_path': [],
            'velocity_samples': [],
            'last_position_for_distance': None,
            'waypoint_count': 0,
            'is_external': True,
        }

        # Navigation control
        self.current_segments = []
        self.wait_points = []
        self.navigation_timeout = 30.0
        self.max_retries_per_segment = 3
        self.retry_counts = {}
        self.segment_start_times = {}
        self.last_feedback_time = {}
        self.active_goal_handles = {}

        # Per-node timeout tracking
        self.per_node_timeout = 30.0
        self.last_waypoint_index = {}
        self.waypoint_start_times = {}

        # Setup pose subscription per il tracking della posizione
        self.setup_pose_subscription()


        # Publishers
        self.state_pub = self.create_publisher(
            String,
            '/graph_navigator_node/state_feedback',
            10
        )

        self.metrics_pub = self.create_publisher(
            String,
            '/graph_navigator_node/metrics_feedback',
            10
        )

        # Subscription per i comandi di path
        self.subscription = self.create_subscription(
            String,
            '/graph_navigator_node/coordination',
            self.path_command_callback,
            10
        )
        
        self.machine_id = socket.gethostname()
        self.process = psutil.Process()
        self.system_metrics_timer = self.create_timer(2.0, self.collect_system_metrics)

        self.get_logger().info(f"ExternalPathExecutor started for {self.robot_name}")

    def collect_system_metrics(self):
        """Raccoglie metriche di sistema per la macchina"""
        if not self.robot_state['current_mission_id']:
            return
            
        try:
            # self.get_logger().info(f"Collecting system metrics for {self.robot_name}")
            cpu_percent = psutil.cpu_percent(interval=None)
            memory_mb = self.process.memory_info().rss / 1024 / 1024
            
            metrics_data = {
                "action": "machine_metrics_update", 
                "mission_id": self.robot_state['current_mission_id'],
                "machine_id": self.machine_id,      
                "robot_names": [self.robot_name],
                "timestamp": time.time(),
                "cpu_percent": cpu_percent,
                "memory_mb": memory_mb
            }
            
            msg = String()
            msg.data = json.dumps(metrics_data)
            self.metrics_pub.publish(msg)
            
        except Exception as e:
            self.get_logger().warn(f"Error collecting system metrics: {e}")
    def setup_pose_subscription(self):
        """Setup subscription per AMCL pose"""
        topic_name = f'/{self.robot_name}/amcl_pose'
        self.create_subscription(
            PoseWithCovarianceStamped,
            topic_name,
            self.pose_callback,
            10
        )
        self.get_logger().info(f"Subscribed to {topic_name}")

    def pose_callback(self, msg):

        if msg.pose is None or msg.pose.pose is None:
            self.get_logger().warn(f"Received invalid pose for {self.robot_name}")
            return
        
        current_time = time.time()
        state = self.robot_state
        
        pos = msg.pose.pose.position
        prev_position = state['current_position']
        state['current_position'] = msg.pose.pose
        state['last_update_time'] = current_time
        
       
        if state['last_position_for_distance'] is not None:
            dx = pos.x - state['last_position_for_distance'][0]
            dy = pos.y - state['last_position_for_distance'][1]
            distance = math.sqrt(dx*dx + dy*dy)
            
            if distance > 0.05:  # Soglia 5cm
                state['last_position_for_distance'] = (pos.x, pos.y)
                
                # Calcola velocità
                if len(state['velocity_samples']) > 0:
                    dt = current_time - state['velocity_samples'][-1]['time']
                    if dt > 0:
                        velocity = distance / dt
                        if 0.0 <= velocity <= 5.0:  # Filtra velocità irrealistiche
                            state['velocity_samples'].append({
                                'velocity': velocity,
                                'time': current_time
                            })
                            if len(state['velocity_samples']) > 100:
                                state['velocity_samples'] = state['velocity_samples'][-100:]
                else:
                    state['velocity_samples'].append({
                        'velocity': 0.0,
                        'time': current_time
                    })
                
                
                # Send metrics per navigazione in corso
                if (state['current_mission_id'] and 
                    state['state'] == RobotState.NAVIGATING):
                    
                    velocity = 0.0
                    if state['velocity_samples']:
                        recent_samples = state['velocity_samples'][-10:]
                        velocity = sum(s['velocity'] for s in recent_samples) / len(recent_samples)

                    self.send_metrics_update(MetricsEvent.NAVIGATION_PROGRESS, {
                        "current_waypoint": state['current_segment_index'],
                        "velocity": velocity,
                        "waypoint_count": state['waypoint_count']
                    })
        else:
            state['last_position_for_distance'] = (pos.x, pos.y)
            state['velocity_samples'].append({'velocity': 0.0, 'time': current_time})
        
        # Aggiorna stato iniziale
        if state['state'] == RobotState.INITIALIZING and prev_position is None:
            state['state'] = RobotState.READY
            self.get_logger().info(f"{self.robot_name} is now ready at ({pos.x:.2f}, {pos.y:.2f})")

    def path_command_callback(self, msg):
        """Callback per comandi di path dal coordinatore principale"""
        try:
            data = json.loads(msg.data)
            if data.get("action") != "execute_path":
                return
            if data.get("robot") != self.robot_name:
                return

            # Aggiorna stato del robot
            self.robot_state['current_mission_id'] = data.get("mission_id")
            self.robot_state['segments'] = data.get("segments", [])
            self.robot_state['wait_nodes'] = data.get("wait_points", [])
            self.robot_state['wait_durations'] = data.get("wait_durations", {})
            self.robot_state['current_segment_index'] = 0
            self.robot_state['total_segments'] = len(self.robot_state['segments'])
            self.robot_state['path_start_time'] = time.time()
            self.robot_state['state'] = RobotState.NAVIGATING

            # Per compatibilità con il codice esistente
            self.current_segments = self.robot_state['segments']
            self.wait_points = self.robot_state['wait_nodes']

            if self.robot_state['current_mission_id']:
                self.send_metrics_update(MetricsEvent.MISSION_START, {
                    "start_time": self.robot_state['path_start_time'],
                    "planned_path_length": sum(len(seg) for seg in self.current_segments),
                    "planned_wait_actions": len(self.wait_points)
                })

            self.get_logger().info(f"Received {len(self.current_segments)} segments with wait points: {self.wait_points}")
            self.execute_next_segment()

        except Exception as e:
            self.get_logger().error(f"Error processing path: {str(e)}")
            self.robot_state['state'] = RobotState.FAILED

    def execute_next_segment(self):
        """Esegue il prossimo segmento"""
        state = self.robot_state
        
        if state['current_segment_index'] >= len(self.current_segments):
            self.get_logger().info(f"{self.robot_name} completed all segments")
            state['state'] = RobotState.REACHED_TARGET
            self.publish_robot_state("REACHED_TARGET")

        segment = self.current_segments[state['current_segment_index']]
        if not segment:
            self.get_logger().warn(f"Empty segment at index {state['current_segment_index']}")
            state['current_segment_index'] += 1
            self.execute_next_segment()
            return

        last_node = segment[-1]
        is_wait_point = last_node in self.wait_points

        # Costruisci waypoints
        waypoints = []
        for i, node_id in enumerate(segment):
            node = self.nodes_by_id.get(node_id)
            if not node:
                self.get_logger().error(f"Node ID {node_id} not found in graph")
                continue

            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = node.x
            pose.pose.position.y = node.y
            pose.pose.position.z = 0.0

            if i < len(segment) - 1:
                next_node = self.nodes_by_id[segment[i+1]]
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

        if is_wait_point:
            waypoints.append(waypoints[-1])

        # Setup tracking per questo segmento
        robot = self.robot_name
        self.segment_start_times[robot] = time.time()
        self.last_feedback_time[robot] = time.time()
        self.last_waypoint_index[robot] = 0
        self.waypoint_start_times[robot] = time.time()
        
        goal = FollowWaypoints.Goal()
        goal.poses = waypoints

        self.get_logger().info(f"Sending segment {state['current_segment_index'] + 1}/{len(self.current_segments)} "
                    f"with {len(waypoints)} poses (wait: {is_wait_point})")
        
        self.client.wait_for_server()
        state['state'] = RobotState.NAVIGATING
        send_future = self.client.send_goal_async(goal, feedback_callback=partial(self.navigation_feedback_callback, robot_name=self.robot_name))
        send_future.add_done_callback(partial(self.goal_response_callback, robot_name=self.robot_name))

    def goal_response_callback(self, future, robot_name=None):
        try:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().error("Goal rejected!")
                self.robot_state['state'] = RobotState.FAILED
                self.send_metrics_update(MetricsEvent.NAVIGATION_FAILURE, {"reason": "goal_rejected"})
                self.publish_robot_state("FAILED")
                return

            if robot_name is None:
                robot_name = self.robot_name
            self.active_goal_handles[robot_name] = goal_handle

            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(partial(self.goal_result_callback, robot_name=robot_name))

        except Exception as e:
            self.get_logger().error(f"Error in goal response: {str(e)}")
            self.robot_state['state'] = RobotState.FAILED
            self.send_metrics_update(MetricsEvent.NAVIGATION_FAILURE, {"reason": str(e)})
            self.publish_robot_state("FAILED")

    def goal_result_callback(self, future, robot_name=None):
        try:
            result = future.result()
            if robot_name is None:
                robot_name = self.robot_name

            # Cleanup
            if robot_name in self.active_goal_handles:
                del self.active_goal_handles[robot_name]
            if robot_name in self.segment_start_times:
                del self.segment_start_times[robot_name]
            if robot_name in self.last_feedback_time:
                del self.last_feedback_time[robot_name]

            state = self.robot_state
            last_node = self.current_segments[state['current_segment_index']][-1]
            self.get_logger().info(f"Segment {state['current_segment_index'] + 1} complete (last node: {last_node})")
            
            # Invia metriche finali
            
             # Path eseguito
            state['waypoint_count'] += len(self.current_segments[state['current_segment_index']])

            # Reset retry count on success
            if robot_name in self.retry_counts:
                self.retry_counts[robot_name] = 0

            # Handle wait
            if last_node in self.wait_points:
                state['state'] = RobotState.WAITING
               
                
                wait_duration = state['wait_durations'].get(str(last_node), 5.0)
                self.get_logger().info(f"Waiting for {wait_duration}s at node {last_node}")
                
                self.send_metrics_update(MetricsEvent.WAIT_START, {
                    "wait_node": last_node,
                    "wait_duration": wait_duration
                })
                self.publish_robot_state("WAITING")
                
                time.sleep(wait_duration)
                state['state'] = RobotState.NAVIGATING

            state['current_segment_index'] += 1
            if state['current_segment_index'] >= len(self.current_segments):
                self.get_logger().info(f"{self.robot_name} completed all segments")
                
                if state['current_mission_id']:
                    
                    self.get_logger().info(f"Mission {state['current_mission_id']} complete for {self.robot_name}")
                    
                    
                    metrics_data = {
                        "total_time": time.time() - state['path_start_time'],
                        "average_velocity": self.calculate_average_velocity(),
                        "total_distance": (time.time() - state['path_start_time']) * self.calculate_average_velocity(),
                        "waypoint_count": state['waypoint_count']
                    }
                    
                    self.get_logger().info(f"Sending mission metrics: {metrics_data}")
                    
                    self.send_metrics_update(MetricsEvent.GOAL_REACHED, metrics_data)
                    state['state'] = RobotState.REACHED_TARGET
                    self.publish_robot_state("REACHED_TARGET")
            else:
                self.execute_next_segment()

        except Exception as e:
            self.get_logger().error(f"Error in goal result: {str(e)}")
            self.robot_state['state'] = RobotState.FAILED
            self.send_metrics_update(MetricsEvent.NAVIGATION_FAILURE, {"reason": str(e)})
            self.publish_robot_state("FAILED")

    def navigation_feedback_callback(self, feedback, robot_name=None):
        try:
            robot = robot_name if robot_name is not None else self.robot_name
            self.last_feedback_time[robot] = time.time()
            
            if hasattr(feedback.feedback, 'current_waypoint'):
                idx = feedback.feedback.current_waypoint
                self.last_waypoint_index[robot] = idx
                self.waypoint_start_times[robot] = time.time()
                
        except Exception as e:
            self.get_logger().warn(f"Error processing navigation feedback: {e}")

    def publish_robot_state(self, state_str):
        """Pubblica lo stato del robot al coordinatore principale"""
        msg = String()
        data = {
            "robot": self.robot_name,
            "state": state_str,
            "segment_index": self.robot_state['current_segment_index'],
            "timestamp": time.time()
        }
        msg.data = json.dumps(data)
        self.state_pub.publish(msg)

    def send_metrics_update(self, event_type: MetricsEvent, data):
        """Invia aggiornamenti metriche al coordinatore principale"""
        if not self.robot_state['current_mission_id']:
            return
            
        metrics_data = {
            "action": "metrics_update",
            "mission_id": self.robot_state['current_mission_id'],
            "robot_id": self.robot_name,
            "event_type": event_type.value,
            "timestamp": time.time(),
            "data": data
        }
        
        msg = String()
        msg.data = json.dumps(metrics_data)
        self.metrics_pub.publish(msg)


    def calculate_average_velocity(self):
        """Calcola velocità media dai campioni"""
        samples = self.robot_state['velocity_samples']
        if not samples:
            return 0.0
        return sum(s['velocity'] for s in samples) / len(samples)
    


    def get_robot_status_summary(self):
        """Ritorna sommario dello stato per debugging"""
        state = self.robot_state
        return {
            'robot_name': self.robot_name,
            'state': state['state'],
            'mission_id': state['current_mission_id'],
            'segment': f"{state['current_segment_index']}/{state['total_segments']}",
            'waypoints': state['waypoint_count'],
            'velocity_avg': f"{self.calculate_average_velocity():.2f}m/s"
        }


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('temp_node')
    robot_name = node.declare_parameter('robot_name', '').get_parameter_value().string_value
    node.destroy_node()
    
    if not robot_name:
        rclpy.shutdown()
        return
        
    executor = ExternalPathExecutor(robot_name)
    try:
        rclpy.spin(executor)
    except KeyboardInterrupt:
        pass
    finally:
        executor.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()