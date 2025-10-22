#!/usr/bin/env python3
import json
import rclpy
from rclpy.node import Node as ROSNode
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from get_graph import load_graph

import os
import random


class GraphLoaderNode(ROSNode):
    def __init__(self):
        super().__init__('graph_loader_node')
        self.declare_parameter('graph_file', 'map.graph')
        self.declare_parameter('path', '')
        
        graph_file = self.get_parameter('graph_file').get_parameter_value().string_value
        path = self.get_parameter('path').get_parameter_value().string_value
        
        self.get_logger().info(f"\n\nLoading graph from {graph_file}, path: {path}\n\n")
        
        self.marker_pub = self.create_publisher(MarkerArray, 'graph_markers', 10)
        self.timer = self.create_timer(2.0, self.publish_markers)

        self.map_info, self.graph = load_graph(graph_file)
        
        origin_file = path + '/robots_origin.json'
        
        origin_file = origin_file.replace("install", "src").replace("share/mapf_evaluation/", "")
        if not os.path.exists(origin_file):
            node_list = list(self.graph.values())
            random.shuffle(node_list)

            num_robots = len(node_list)
            robot_origins = {
                f"robot{i+1}": [node_list[i].x, node_list[i].y, 0.0, node_list[i].id]
                for i in range(num_robots)
            }

            with open(origin_file, 'w') as f:
                json.dump(robot_origins, f, indent=4)

            self.get_logger().info(f"Generated new {origin_file} with {num_robots} robot origins")
        else:
            self.get_logger().info(f"Using existing {origin_file}")
            
        self.get_logger().info(f"Graph loaded with {len(self.graph)} nodes and {sum([len(node.edges) for node in self.graph.values()])} edges")

        for node in self.graph.values():
            self.get_logger().info(f"Node: {node.id} ({node.x}, {node.y})")

    def publish_markers(self):
        self.publish_nodes()
        self.publish_edges()

    

    def publish_nodes(self):
        marker_array = MarkerArray()

        # Marker per i punti verdi
        points_marker = Marker()
        points_marker.header.frame_id = "map"
        points_marker.header.stamp = self.get_clock().now().to_msg()
        points_marker.ns = "nodes"
        points_marker.id = 0
        points_marker.type = Marker.POINTS
        points_marker.action = Marker.ADD
        points_marker.scale.x = 0.2
        points_marker.scale.y = 0.2
        points_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
        points_marker.lifetime.sec = 5

        for node in self.graph.values():
            pt = Point()
            pt.x = node.x
            pt.y = node.y
            pt.z = 0.0
            points_marker.points.append(pt)

        marker_array.markers.append(points_marker)

        # Marker di testo per ogni nodo
        for node in self.graph.values():
            text_marker = Marker()
            text_marker.header.frame_id = "map"
            text_marker.header.stamp = self.get_clock().now().to_msg()
            text_marker.ns = "node_ids"
            text_marker.id = 1000 + node.id
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = node.x
            text_marker.pose.position.y = node.y
            text_marker.pose.position.z = 0.3
            text_marker.scale.z = 0.3
            text_marker.color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=1.0)  # NERO
            text_marker.text = str(node.id)
            text_marker.lifetime.sec = 5

            marker_array.markers.append(text_marker)

        self.marker_pub.publish(marker_array)

    def publish_edges(self):
        marker_array = MarkerArray()

        for node in self.graph.values():
            marker = Marker()
            marker.header.frame_id = "map"
            marker.type = Marker.LINE_LIST
            marker.action = Marker.ADD
            marker.ns = "edges"
            marker.id = node.id
            marker.scale.x = 0.05
            marker.color = ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0)

            start_pt = Point()
            start_pt.x = node.x #* self.map_info['resolution'] + self.map_info['origin_x']
            start_pt.y = node.y #* self.map_info['resolution'] + self.map_info['origin_y']
            start_pt.z = 0.0
            for edge in node.edges:
                target = self.graph.get(edge[0])
                if target:
                    end_pt = Point()
                    end_pt.x = target.x #* self.map_info['resolution'] + self.map_info['origin_x']
                    end_pt.y = target.y #* self.map_info['resolution'] + self.map_info['origin_y']
                    end_pt.z = 0.0
                    marker.points.append(start_pt)
                    marker.points.append(end_pt)

            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = GraphLoaderNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


