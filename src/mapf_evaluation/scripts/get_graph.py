#!/usr/bin/env python3
import os


class Node:
    def __init__(self, node_id, x, y):
        self.id = node_id
        self.x = x  # in world units (meters)
        self.y = y
        self.edges = []  # (target_id, direction, weight)

    def add_edge(self, target_id, direction, weight):
        self.edges.append((target_id, direction, weight))

    def __repr__(self):
        return f"Node({self.id}, ({self.x:.2f}, {self.y:.2f}), edges={self.edges})"

def load_graph(file_path):
    graph = {}
    with open(file_path, 'r') as f:
        lines = [line.strip() for line in f if line.strip()]

    map_info = {
        "num_nodes": int(lines[0]),
        "width": int(lines[1]),
        "height": int(lines[2]),
        "resolution": float(lines[3]),
        "origin_x": float(lines[4]),
        "origin_y": float(lines[5]),
    }

    resolution = map_info['resolution']
    origin_x = map_info['origin_x']
    origin_y = map_info['origin_y']

    i = 6
    while i < len(lines):
        node_id = int(lines[i])
        x_px = int(lines[i + 1])
        y_px = int(lines[i + 2])
        num_edges = int(lines[i + 3])

        # pixel to meters (only first 2 digits after comma)
        
        x = round(x_px * resolution + origin_x,2)
        y = round(y_px * resolution + origin_y,2)

        node = Node(node_id, x, y)

        j = i + 4
        for _ in range(num_edges):
            target_id = int(lines[j])
            direction = lines[j + 1]
            weight = int(lines[j + 2])
            node.add_edge(target_id, direction, weight)
            j += 3

        graph[node_id] = node
        i = j

    return map_info, graph


if __name__ == "__main__":
    map_info, graph = load_graph(os.path.join(os.path.dirname(__file__), "../flatland_worlds/cumberland/map.graph"))
    print(map_info)
    print(graph)
