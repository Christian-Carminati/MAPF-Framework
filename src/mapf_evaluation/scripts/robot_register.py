#!/usr/bin/env python3
"""
Nodo per auto-registrazione dei robot remoti con il coordinatore principale.
Questo nodo invia automaticamente la richiesta di registrazione quando i robot remoti sono pronti.
"""

import json
import time
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped
from functools import partial


# Enum per stati robot (semplificata per uso remoto)
class RemoteRobotState:
    INITIALIZING = "initializing"
    READY = "ready"
    REGISTERED = "registered"


class RobotRegister(Node):
    def __init__(self):
        super().__init__('robot_register')
        
        # Parametri
        self.declare_parameters(namespace='', parameters=[
            ('robot_names', rclpy.Parameter.Type.STRING_ARRAY),
            ('target_topic', '/graph_navigator_node/register_robots'),
            ('registration_delay', 8.0),
            ('max_attempts', 10),
            ('retry_interval', 5.0),
            ('initial_poses_file', '')
        ])
        
        self.robot_names = self.get_parameter('robot_names').get_parameter_value().string_array_value
        self.target_topic = self.get_parameter('target_topic').value
        self.registration_delay = self.get_parameter('registration_delay').value
        self.max_attempts = self.get_parameter('max_attempts').value
        self.retry_interval = self.get_parameter('retry_interval').value
        self.initial_poses_file = self.get_parameter('initial_poses_file').value
        
        # Carica pose iniziali dal file
        self.initial_poses = self.load_initial_poses()
        
        # Publisher per registrazione
        self.registration_pub = self.create_publisher(
            String, 
            self.target_topic, 
            10
        )
        
        # Publishers per initial pose di ogni robot
        self.initial_pose_publishers = {}
        for robot_name in self.robot_names:
            topic_name = f'/{robot_name}/initialpose'
            self.initial_pose_publishers[robot_name] = self.create_publisher(
                PoseWithCovarianceStamped,
                topic_name,
                10
            )
        
        # Subscriber per conferme di registrazione
        self.confirmation_sub = self.create_subscription(
            String,
            '/graph_navigator_node/coordination',
            self.registration_confirmation_callback,
            10
        )
        
        # Stato dei robot - VERSIONE MIGLIORATA
        self.robot_states = {}
        self.robots_ready = set()
        self.robots_initialized = set()
        self.registration_sent = False
        self.registration_confirmed = False
        self.registration_attempts = 0
        self.start_time = time.time()
        
        # Inizializza stati robot
        self.setup_robot_states()
        
        # Subscribers per pose dei robot
        self.setup_pose_subscriptions()
        
        # Timer per controllo e registrazione
        self.create_timer(1.0, self.check_robots_status)
        self.create_timer(self.retry_interval, self.retry_registration)
        self.create_timer(2.0, self.publish_initial_poses)
        
        self.get_logger().info(f"Robot register started for robots: {self.robot_names}")
        self.get_logger().info(f"Target registration topic: {self.target_topic}")
        self.get_logger().info(f"Initial poses loaded: {list(self.initial_poses.keys())}")
    
    def setup_robot_states(self):
        """Inizializza gli stati dei robot"""
        for robot_name in self.robot_names:
            self.robot_states[robot_name] = {
                'state': RemoteRobotState.INITIALIZING,
                'current_position': None,
                'last_update_time': time.time(),
            }
    
    def load_initial_poses(self):
        """Carica le pose iniziali dal file JSON"""
        initial_poses = {}
        
        if not self.initial_poses_file:
            self.get_logger().warn("No initial poses file specified, using default poses")
            for robot_name in self.robot_names:
                initial_poses[robot_name] = (0.0, 0.0, 0.0)
            return initial_poses
            
        try:
            with open(self.initial_poses_file, 'r') as f:
                poses = json.load(f)
                for robot_name in self.robot_names:
                    if robot_name in poses:
                        pose_data = poses[robot_name]
                        if isinstance(pose_data, list) and len(pose_data) >= 3:
                            initial_poses[robot_name] = tuple(pose_data[:3])
                        else:
                            self.get_logger().error(f"Invalid pose format for {robot_name}")
                            initial_poses[robot_name] = (0.0, 0.0, 0.0)
                    else:
                        self.get_logger().error(f"No initial pose for {robot_name} in config file")
                        initial_poses[robot_name] = (0.0, 0.0, 0.0)
                        
        except Exception as e:
            self.get_logger().error(f"Error loading initial poses: {str(e)}")
            for robot_name in self.robot_names:
                initial_poses[robot_name] = (0.0, 0.0, 0.0)
        
        return initial_poses
    
    def publish_initial_poses(self):
        """Pubblica le pose iniziali per i robot non ancora inizializzati"""
        current_time = time.time()
        
        if current_time - self.start_time < 3.0:
            return
            
        for robot_name in self.robot_names:
            state = self.robot_states[robot_name]
            if state['state'] != RemoteRobotState.INITIALIZING:
                continue
                
            if robot_name in self.initial_poses:
                x, y, yaw = self.initial_poses[robot_name]
                
                msg = PoseWithCovarianceStamped()
                msg.header.frame_id = 'map'
                msg.header.stamp = self.get_clock().now().to_msg()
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
                
                if robot_name not in self.robots_ready:
                    self.get_logger().info(f"Publishing initial pose for {robot_name}: ({x:.2f}, {y:.2f}, {yaw:.2f})")
    
    def setup_pose_subscriptions(self):
        """Setup subscriptions per le pose dei robot"""
        for robot_name in self.robot_names:
            topic_name = f'/{robot_name}/amcl_pose'
            self.create_subscription(
                PoseWithCovarianceStamped,
                topic_name,
                partial(self.pose_callback, robot_name=robot_name),
                10
            )
            self.get_logger().info(f"Subscribed to {topic_name}")
    
    def pose_callback(self, msg, robot_name):
      
        if msg.pose is None or msg.pose.pose is None:
            self.get_logger().warn(f"Received invalid pose for {robot_name}")
            return
        
        current_time = time.time()
        state = self.robot_states.get(robot_name)
        if not state:
            self.get_logger().warn(f"No state found for robot {robot_name}")
            return
        
        pos = msg.pose.pose.position
        prev_position = state['current_position']
        state['current_position'] = msg.pose.pose
        state['last_update_time'] = current_time
        

        
        # Aggiorna stato del robot
        if state['state'] == RemoteRobotState.INITIALIZING and prev_position is None:
            state['state'] = RemoteRobotState.READY
            self.robots_ready.add(robot_name)
            self.robots_initialized.add(robot_name)
            self.get_logger().info(f"{robot_name} is now ready at ({pos.x:.2f}, {pos.y:.2f})")
    
    def check_robots_status(self):
        """Controlla se tutti i robot sono pronti e invia registrazione"""
        if self.registration_confirmed:
            return
        
        current_time = time.time()
        
        # Attendi il delay iniziale
        if current_time - self.start_time < self.registration_delay:
            return
        
        # Controlla se tutti i robot sono pronti
        all_ready = len(self.robots_ready) >= len(self.robot_names)
        
        if all_ready and not self.registration_sent:
            self.get_logger().info("All robots ready, sending registration...")
            self.send_registration()
        elif len(self.robots_ready) > 0 and not self.registration_sent:
            ready_list = list(self.robots_ready)
            missing_robots = set(self.robot_names) - self.robots_ready
            self.get_logger().info(f"Waiting for robots... Ready: {ready_list}, Missing: {list(missing_robots)}")
    
    def send_registration(self):
        """Invia richiesta di registrazione"""
        try:
            # Prepara dati di registrazione con pose correnti
            poses_data = {}
            for robot_name in self.robot_names:
                state = self.robot_states[robot_name]
                if state['current_position']:
                    # Usa pose corrente dalla callback
                    pos = state['current_position']
                    poses_data[robot_name] = {
                        'x': pos.position.x,
                        'y': pos.position.y,
                        'qz': pos.orientation.z,
                        'qw': pos.orientation.w,
                        'timestamp': state['last_update_time']
                    }
                else:
                    # Usa pose iniziali come fallback
                    if robot_name in self.initial_poses:
                        x, y, yaw = self.initial_poses[robot_name]
                        poses_data[robot_name] = {
                            'x': x,
                            'y': y,
                            'qz': math.sin(yaw/2),
                            'qw': math.cos(yaw/2),
                            'timestamp': time.time()
                        }
                    else:
                        # Pose di default finale
                        poses_data[robot_name] = {
                            'x': 0.0,
                            'y': 0.0,
                            'qz': 0.0,
                            'qw': 1.0,
                            'timestamp': time.time()
                        }
            
            registration_data = {
                "action": "register_additional_robots",
                "robots": self.robot_names,
                "poses": poses_data,
                "timestamp": time.time(),
                "source": "remote_register"
            }
            
            msg = String()
            msg.data = json.dumps(registration_data)
            
            # Pubblica più volte per assicurarsi che arrivi
            for _ in range(3):
                self.registration_pub.publish(msg)
                time.sleep(0.1)
            
            self.registration_sent = True
            self.registration_attempts += 1
            
            self.get_logger().info(f"Registration request sent (attempt {self.registration_attempts})")
            self.get_logger().info(f"Registered robots: {self.robot_names}")
            self.get_logger().info(f"Poses data: {poses_data}")
            
        except Exception as e:
            self.get_logger().error(f"Error sending registration: {str(e)}")
    
    def retry_registration(self):
        """Retry registration se non confermata"""
        if (self.registration_sent and 
            not self.registration_confirmed and 
            self.registration_attempts < self.max_attempts):
            
            self.get_logger().warn(f"Registration not confirmed, retrying... (attempt {self.registration_attempts + 1}/{self.max_attempts})")
            self.registration_sent = False
        elif self.registration_attempts >= self.max_attempts:
            self.get_logger().error("Max registration attempts reached. Check if main coordinator is running.")
    
    def registration_confirmation_callback(self, msg):
        """Callback per conferme di registrazione"""
        try:
            data = json.loads(msg.data)
            
            if data.get('action') == 'registration_confirmed':
                registered_robots = data.get('registered_robots', [])
                
                our_robots_registered = set(self.robot_names).intersection(set(registered_robots))
                
                if our_robots_registered:
                    self.registration_confirmed = True
                    self.get_logger().info(f"Registration confirmed for robots: {list(our_robots_registered)}")
                    self.get_logger().info(f"Total robots in system: {data.get('total_robots', 'unknown')}")
                    
                    # Aggiorna stato dei robot registrati
                    for robot_name in our_robots_registered:
                        if robot_name in self.robot_states:
                            self.robot_states[robot_name]['state'] = RemoteRobotState.REGISTERED
                        self.robots_initialized.add(robot_name)
                        
                else:
                    self.get_logger().warn("Registration confirmation received but our robots not included")
                    
        except Exception as e:
            self.get_logger().error(f"Error parsing registration confirmation: {str(e)}")

    def get_robot_status_summary(self):
        """Restituisce un riassunto dello stato dei robot"""
        summary = {}
        for robot_name, state in self.robot_states.items():
            summary[robot_name] = {
                'state': state['state'],
                'position': f"({state['current_position'].position.x:.2f}, {state['current_position'].position.y:.2f})" if state['current_position'] else "None",
            }
        return summary


def main(args=None):
    rclpy.init(args=args)
    
    try:
        register = RobotRegister()
        rclpy.spin(register)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error in robot register: {str(e)}")
    finally:
        try:
            register.destroy_node()
        except:
            pass
        rclpy.shutdown()

if __name__ == '__main__':
    main()