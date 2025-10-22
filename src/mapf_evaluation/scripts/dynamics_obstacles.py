#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose2D, TransformStamped
from nav_msgs.msg import Odometry
from flatland_msgs.srv import SpawnModel, DeleteModel
from tf2_ros import TransformBroadcaster
import math
import random
import time
from threading import Lock


class DynamicObstaclesNode(Node):
    def __init__(self):
        super().__init__('dynamic_obstacles_node')
        
        # Parametri configurabili
        self.declare_parameter('num_obstacles', 3)
        self.declare_parameter('obstacle_model_file', '')
        self.declare_parameter('world_bounds', [0.0, 0.0, 20.0, 20.0])
        self.declare_parameter('map_yaml_file', '')
        self.declare_parameter('obstacle_speed_range', [0.1, 0.5])
        self.declare_parameter('path_change_probability', 0.02)
        self.declare_parameter('spawn_delay', 3.0)
        self.declare_parameter('update_frequency', 10.0)
        self.declare_parameter('random_seed', -1)  # -1 = random, else use specified seed
        
        # Parametri
        self.num_obstacles = self.get_parameter('num_obstacles').value
        self.obstacle_model_file = self.get_parameter('obstacle_model_file').value
        self.world_bounds = self.get_parameter('world_bounds').value
        self.map_yaml_file = self.get_parameter('map_yaml_file').value
        self.speed_range = self.get_parameter('obstacle_speed_range').value
        self.path_change_prob = self.get_parameter('path_change_probability').value
        self.spawn_delay = self.get_parameter('spawn_delay').value
        self.update_freq = self.get_parameter('update_frequency').value
        
        # Seed deterministico
        seed_param = self.get_parameter('random_seed').value
        self.current_seed: int = None
        if seed_param >= 0:
            random.seed(seed_param)
            self.get_logger().info(f'Random seed impostato a: {seed_param}')
            self.current_seed = seed_param
        else:
            self.current_seed = int(time.time() * 1000) % (2**32)
            random.seed(self.current_seed)
            self.get_logger().info(f'Random seed auto-generato: {self.current_seed}')
        
        # Carica bounds dalla mappa se specificato
        if self.map_yaml_file:
            self.world_bounds = self.load_map_bounds(self.map_yaml_file)
        
        # Client per servizi Flatland
        self.spawn_client = self.create_client(SpawnModel, '/spawn_model')
        self.delete_client = self.create_client(DeleteModel, '/delete_model')
        
        # Publishers, subscribers e TF
        self.cmd_publishers = {}
        self.odom_subscribers = {}
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Stato
        self.obstacles = {}
        self.obstacles_lock = Lock()
        self.spawned = False
        
        # Timers
        self.update_timer = self.create_timer(1.0 / self.update_freq, self.update_obstacles_callback)
        self.tf_timer = self.create_timer(0.05, self.publish_tf_callback)
        self.spawn_timer = self.create_timer(self.spawn_delay, self.spawn_all_obstacles)
        
        self.get_logger().info(f'Dynamic Obstacles Node avviato con {self.num_obstacles} ostacoli')
        self.get_logger().info(f'World bounds: {self.world_bounds}')

    # =============================
    # MAPPA E OCCUPAZIONE
    # =============================

    def load_map_bounds(self, map_yaml_path):
        """Carica bounds e genera mappa di occupazione"""
        import yaml
        import numpy as np
        from PIL import Image
        import os

        try:
            with open(map_yaml_path, 'r') as file:
                map_data = yaml.safe_load(file)

            resolution = map_data.get('resolution', 0.05)
            origin = map_data.get('origin', [0.0, 0.0, 0.0])
            image_path = map_data.get('image', '')
            if image_path and not image_path.startswith('/'):
                map_dir = os.path.dirname(map_yaml_path)
                image_path = os.path.join(map_dir, image_path)

            img = Image.open(image_path).convert('L')
            width, height = img.size
            img_data = np.array(img)

            # 1 = libero, 0 = occupato
            self.occupancy_map = (img_data > 250).astype(np.uint8)
            self.map_info = {
                'resolution': resolution,
                'origin': origin,
                'width': width,
                'height': height
            }

            min_x = origin[0]
            min_y = origin[1]
            max_x = min_x + width * resolution
            max_y = min_y + height * resolution
            bounds = [min_x, min_y, max_x, max_y]

            self.get_logger().info(f'Mappa caricata ({width}x{height}), bounds={bounds}')
            return bounds

        except Exception as e:
            self.get_logger().warn(f'Errore caricamento mappa: {e}')
            self.occupancy_map = None
            return self.world_bounds

    def is_free_space(self, x, y):
        """Controlla se la cella corrispondente a (x, y) è libera"""
        if not hasattr(self, 'occupancy_map') or self.occupancy_map is None:
            return True  # fallback
        
        info = self.map_info
        res = info['resolution']
        ox, oy, _ = info['origin']

        px = int((x - ox) / res)
        py = int((y - oy) / res)
        py = info['height'] - py - 1  # inverti Y

        if px < 0 or py < 0 or px >= info['width'] or py >= info['height']:
            return False

        return self.occupancy_map[py, px] == 1

    def generate_free_position(self, max_attempts=100):
        """Genera una posizione casuale all’interno di celle libere"""
        for _ in range(max_attempts):
            x = random.uniform(self.world_bounds[0] + 1, self.world_bounds[2] - 1)
            y = random.uniform(self.world_bounds[1] + 1, self.world_bounds[3] - 1)
            if self.is_free_space(x, y):
                return x, y
        self.get_logger().warn('Nessuna posizione libera trovata dopo molti tentativi')
        return None, None

    # =============================
    # SPAWN OSTACOLI
    # =============================

    def spawn_all_obstacles(self):
        """Spawna tutti gli ostacoli in posizioni libere"""
        if self.spawned:
            return

        self.get_logger().info(f'Inizio spawn ostacoli con seed: {self.current_seed}')
        random.seed(self.current_seed)

        initial_states = []
        for i in range(self.num_obstacles):
            x, y = self.generate_free_position()
            if x is None:
                continue

            theta = random.uniform(0, 2 * math.pi)
            speed = random.uniform(self.speed_range[0], self.speed_range[1])
            direction = random.uniform(0, 2 * math.pi)
            angular = random.uniform(-0.5, 0.5)

            initial_states.append({
                'x': x, 'y': y, 'theta': theta,
                'speed': speed, 'direction': direction, 'angular': angular
            })

        for i, state in enumerate(initial_states):
            obstacle_name = f'dynamic_obstacle_{i}'
            self.spawn_obstacle_deterministic(obstacle_name, state)
            time.sleep(0.5)

        self.spawned = True
        self.spawn_timer.cancel()
        self.get_logger().info(f'Spawn completato: {len(initial_states)} ostacoli')

    def spawn_obstacle_deterministic(self, name, initial_state):
        """Spawn con posizione predefinita"""
        x = initial_state['x']
        y = initial_state['y']
        theta = initial_state['theta']
        self.get_logger().info(f'Spawn {name} a ({x:.2f}, {y:.2f}, θ={theta:.2f})')

        request = SpawnModel.Request()
        request.yaml_path = self.obstacle_model_file
        request.name = name
        request.ns = name
        request.pose.x = x
        request.pose.y = y
        request.pose.theta = theta

        try:
            self.spawn_client.call_async(request)
        except Exception as e:
            self.get_logger().error(f'Errore spawn {name}: {e}')
            return

        vel = Twist()
        vel.linear.x = initial_state['speed'] * math.cos(initial_state['direction'])
        vel.linear.y = initial_state['speed'] * math.sin(initial_state['direction'])
        vel.angular.z = initial_state['angular']

        with self.obstacles_lock:
            self.obstacles[name] = {
                'pose': Pose2D(x=x, y=y, theta=theta),
                'velocity': Twist(),
                'target_velocity': vel,
                'last_direction_change': self.get_clock().now(),
                'obstacle_id': int(name.split('_')[-1])
            }

        self.cmd_publishers[name] = self.create_publisher(Twist, '/cmd_vel', 10)
        if name not in self.odom_subscribers:
            self.odom_subscribers[name] = self.create_subscription(
                Odometry, 'odom',
                lambda msg, name=name: self.odom_callback(msg, name), 10
            )

    # =============================
    # CALLBACKS
    # =============================

    def odom_callback(self, msg, obstacle_name):
        with self.obstacles_lock:
            if obstacle_name in self.obstacles:
                pose = self.obstacles[obstacle_name]['pose']
                pose.x = msg.pose.pose.position.x
                pose.y = msg.pose.pose.position.y
                quat = msg.pose.pose.orientation
                siny_cosp = 2 * (quat.w * quat.z + quat.x * quat.y)
                cosy_cosp = 1 - 2 * (quat.y * quat.y + quat.z * quat.z)
                pose.theta = math.atan2(siny_cosp, cosy_cosp)

    def update_obstacles_callback(self):
        if not self.spawned:
            return

        current_time = self.get_clock().now()
        with self.obstacles_lock:
            for name, obstacle in self.obstacles.items():
                obstacle_id = obstacle.get('obstacle_id', 0)
                state = random.getstate()
                change_seed = (self.current_seed + obstacle_id * 1000 + int(current_time.nanoseconds / 1e9)) % (2**32)
                random.seed(change_seed)

                if random.random() < self.path_change_prob:
                    random.setstate(state)
                    obstacle['target_velocity'] = self.generate_random_velocity(obstacle_id)
                    obstacle['last_direction_change'] = current_time
                else:
                    random.setstate(state)

                self.check_world_boundaries(obstacle)
                obstacle['velocity'] = self.smooth_velocity_transition(obstacle['velocity'], obstacle['target_velocity'])

                if name in self.cmd_publishers:
                    self.cmd_publishers[name].publish(obstacle['velocity'])

    def publish_tf_callback(self):
        if not self.spawned:
            return

        current_time = self.get_clock().now()
        with self.obstacles_lock:
            for name, obstacle in self.obstacles.items():
                t = TransformStamped()
                t.header.stamp = current_time.to_msg()
                t.header.frame_id = 'map'
                t.child_frame_id = 'odom'
                t.transform.translation.x = obstacle['pose'].x
                t.transform.translation.y = obstacle['pose'].y
                t.transform.translation.z = 0.0
                theta = obstacle['pose'].theta
                t.transform.rotation.z = math.sin(theta / 2.0)
                t.transform.rotation.w = math.cos(theta / 2.0)
                self.tf_broadcaster.sendTransform(t)

    # =============================
    # UTILITY
    # =============================

    def generate_random_velocity(self, obstacle_id=None):
        vel = Twist()
        if obstacle_id is not None:
            state = random.getstate()
            sub_seed = (self.current_seed + obstacle_id * 1000) % (2**32)
            random.seed(sub_seed)
            speed = random.uniform(self.speed_range[0], self.speed_range[1])
            direction = random.uniform(0, 2 * math.pi)
            angular = random.uniform(-0.5, 0.5)
            random.setstate(state)
        else:
            speed = random.uniform(self.speed_range[0], self.speed_range[1])
            direction = random.uniform(0, 2 * math.pi)
            angular = random.uniform(-0.5, 0.5)
        vel.linear.x = speed * math.cos(direction)
        vel.linear.y = speed * math.sin(direction)
        vel.angular.z = angular
        return vel

    def smooth_velocity_transition(self, current_vel, target_vel, alpha=0.1):
        smooth_vel = Twist()
        smooth_vel.linear.x = current_vel.linear.x + alpha * (target_vel.linear.x - current_vel.linear.x)
        smooth_vel.linear.y = current_vel.linear.y + alpha * (target_vel.linear.y - current_vel.linear.y)
        smooth_vel.angular.z = current_vel.angular.z + alpha * (target_vel.angular.z - current_vel.angular.z)
        return smooth_vel

    def check_world_boundaries(self, obstacle):
        pose = obstacle['pose']
        vel = obstacle['target_velocity']
        margin = 0.5
        if pose.x <= self.world_bounds[0] + margin and vel.linear.x < 0:
            vel.linear.x = abs(vel.linear.x)
        elif pose.x >= self.world_bounds[2] - margin and vel.linear.x > 0:
            vel.linear.x = -abs(vel.linear.x)
        if pose.y <= self.world_bounds[1] + margin and vel.linear.y < 0:
            vel.linear.y = abs(vel.linear.y)
        elif pose.y >= self.world_bounds[3] - margin and vel.linear.y > 0:
            vel.linear.y = -abs(vel.linear.y)

    def destroy_node(self):
        for name in list(self.obstacles.keys()):
            request = DeleteModel.Request()
            request.name = name
            try:
                self.delete_client.call_async(request)
            except Exception as e:
                self.get_logger().warn(f'Errore rimozione {name}: {e}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = DynamicObstaclesNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if 'node' in locals():
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
