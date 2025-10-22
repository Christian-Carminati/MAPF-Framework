#!/usr/bin/env python3
"""Converter utility: Pogema scenarios -> Flatland/MapfEvaluation workspace files"""

import json
import argparse
from pathlib import Path
from typing import Dict, List, Tuple
import numpy as np
from PIL import Image
import yaml
import pogema
from pogema import GridConfig, pogema_v0
import gymnasium as gym
from read_pogema_grid import load_maze_as_string

from pogema_generator import create_warehouse_config

def save_pgm(grid: np.ndarray, out_path: Path) -> None:
    """
    Saves a numpy array as a PGM image.

    Args:
        grid (np.ndarray): The numpy array to save as a PGM image.
        out_path (Path): The path where the PGM image will be saved.

    Returns:
        None
    """
    img = Image.fromarray(grid, mode='L')
    img.save(out_path)


def str_presenter(dumper, data):
    return dumper.represent_scalar('tag:yaml.org,2002:str', data, style='"')




def write_map_yaml(map_name: str, resolution: float, out_dir: Path) -> None:
    """
    Saves the map yaml file to the specified directory.

    Args:
        map_name (str): The name of the map.
        resolution (float): The resolution of the map in meters/pixel.
        out_dir (Path): The directory where the map yaml file will be saved.

    Returns:
        None
    """
    map_yaml = {
        'image': f'{map_name}.pgm',
        'resolution': resolution,
        'origin': [0.0, 0.0, 0.0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.19
    }
    with open(out_dir / 'map.yaml', 'w') as f:
        yaml.dump(map_yaml, f, default_flow_style=None, sort_keys=False, indent=2)


def write_world_yaml(map_name: str, robots_origin: dict, out_dir: Path, resolution: float) -> None:
    """
    Saves the world yaml file to the specified directory.

    Args:
        map_name (str): The name of the map.
        robots_origin (dict): A dictionary containing the origin of each robot.
        out_dir (Path): The directory where the world yaml file will be saved.
        resolution (float): The resolution of the map in meters/pixel.

    Returns:
        None
    """
    models = []
    #Robots_origin content: {'robot1': [5.425000000000001, 5.425000000000001, 0.0, 0], 'robot2': [9.025, 5.425000000000001, 0.0, 1], 'robot3': [12.625000000000002, 5.425000000000001, 0.0, 2], 'robot4': [16.224999999999998, 5.425000000000001, 0.0, 3], 'robot5': [19.825, 5.425000000000001, 0.0, 4]}
    for i, (robot_name, rg) in enumerate(robots_origin.items()):
        sx, sy = rg[0], rg[1]
        models.append({
            'name': f'serp{i+1}',  # Use the actual robot_name
            'model': f"../../flatland_models/serp{i+1}_namespaced.model.yaml",
            'namespace': "",
            'pose': [round(float(sx), 2), round(float(sy), 2), 0.0]
        })

    world = {
        'properties': {},
        'layers': [
            {
                'name': "static",
                'map': "map.yaml",
                'color': [0.4, 0.4, 0.4, 1]
            }
        ],
        'models': models
    }
    with open(out_dir / 'world.yaml', 'w') as f:
        yaml.dump(world, f, default_flow_style=None, sort_keys=False, indent=2)



def write_map_graph_scaled_centered(
    small_grid: np.ndarray, 
    out_dir: Path, 
    resolution: float, 
    scale: int = 1
) -> Tuple[Dict[Tuple[int, int], int], List[Dict[str, int]]]:
    """
    Saves the map graph to the specified directory.

    Args:
        small_grid (np.ndarray): The small grid to be scaled.
        out_dir (Path): The directory where the map graph file will be saved.
        resolution (float): The resolution of the map in meters/pixel.
        scale (int): The scale to be applied to the small grid.

    Returns:
        id_map (Dict[Tuple[int, int], int]): A dictionary mapping the logical coordinates to node ids.
        nodes (List[Dict[str, int]]): A list of dictionaries containing the node information.
    """
    h, w = small_grid.shape
    w_scaled = w * scale
    h_scaled = h * scale
    nodes = []
    id_map = {}
    nid = 0
    
    for i in range(h):
        for j in range(w):
            if small_grid[i, j] == 255:  # cella libera
                # Posiziona il nodo al CENTRO del blocco scalato
                center_i = i * scale + scale // 2
                center_j = j * scale + scale // 2
                
                # Mappaia dalle coordinate logiche che dalle coordinate pixel del centro
                id_map[(i, j)] = nid  # coordinate logiche originali
                id_map[(center_i, center_j)] = nid  # coordinate pixel del centro
                
                nodes.append({
                    'id': nid, 
                    'logical_i': i, 'logical_j': j,
                    'pixel_i': center_i, 'pixel_j': center_j
                })
                nid += 1

    with open(out_dir / 'map.graph', 'w') as f:
        f.write(f"{len(nodes)}\n")
        f.write(f"{w_scaled}\n") 
        f.write(f"{h_scaled}\n")
        f.write(f"{resolution}\n")
        f.write("0.0\n0.0\n\n")

        dirs = [(0,1), (1,0), (0,-1), (-1,0)]
        for n in nodes:
            logical_i, logical_j = n['logical_i'], n['logical_j']
            pixel_i, pixel_j = n['pixel_i'], n['pixel_j']
            
            # Trova vicini nella griglia logica
            neigh_ids = []
            for di, dj in dirs:
                ni, nj = logical_i + di, logical_j + dj
                if 0 <= ni < h and 0 <= nj < w and small_grid[ni, nj] == 255:
                    neigh_id = id_map[(ni, nj)]
                    neigh_ids.append(neigh_id)
                    
            inverted_pixel_i = h_scaled - 1 - pixel_i

            f.write(f"{n['id']}\n")
            f.write(f"{pixel_j}\n")  # x coordinate (pixel center)
            f.write(f"{inverted_pixel_i}\n")  # y coordinate (pixel center), now inverted
            f.write(f"{len(neigh_ids)}\n")
            for nb_id in neigh_ids:
                f.write(f"{nb_id}\n")
                f.write("0\n")  # direction (0 = no specific direction)
                f.write("1\n")  # weight (1 = unit cost)

    return id_map, nodes


def convert_pogema_from_config(config: GridConfig, out_dir, map_name='pogema_map', resolution=0.05, path=None):
    """Converte scenario POGEMA usando GridConfig"""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    # Crea ambiente
    grid_config = None
    if path:
        environment_grid = load_maze_as_string(path)
        
        agents_positions = [[0, 0], [0, 1], [0, 2], [0, 3], [0, 4]]
        targets = [[4, 0], [4, 1], [4, 2], [4, 3], [4, 4]]    
        
        grid_config = GridConfig(
            map=environment_grid,
            agents_xy=agents_positions,
            targets_xy=targets,
            empty_outside=True,
            observation_type='MAPF'
            # size=5,
        )
    else:
        grid_config = config
    
   
    # env = gym.make("Pogema-v0", grid_config=config)
    env = pogema_v0(grid_config=grid_config)
    observations, info = env.reset(seed=config.seed) # type: ignore
    
    print(f"Generato scenario con:")
    print(f"  - Agenti: {config.num_agents}")
    print(f"  - Dimensioni: {config.size}x{config.size}")
    print(f"  - Densità ostacoli: {config.density}")
    print(f"  - Seed: {config.seed}")

    # Estrai griglia e posizioni
    obstacles = env.unwrapped.grid.get_obstacles() # type: ignore
    
    print(f"Grid shape: {obstacles.shape}")
    print(f"Grid obstacles:\n{obstacles}")
    
    # String to List[List[str]]
    # environment_grid = [list(row) for row in environment_grid.strip().split('\n')]
    # print(f"Environment grid:\n{environment_grid}")
    # grid = np.where(environment_grid == '.', 255, 0).astype(np.uint8)
    
    
    # remove the 4 first and last rows and columns 
    obstacles = np.delete(obstacles, [0, 1, 2, 3], axis=0)
    obstacles = np.delete(obstacles, [0, 1, 2, 3], axis=1)
    obstacles = np.delete(obstacles, [-1, -2, -3, -4], axis=0)
    obstacles = np.delete(obstacles, [-1, -2, -3, -4], axis=1)

    grid = np.where(obstacles == 0, 255, 0).astype(np.uint8)
    print(f"Converted grid (255=free, 0=obstacle):\n{grid}")
    
    
    # print(f"\n\n  - Posizioni agenti: {agents_positions}")
    # print(f"  - Target: {targets}")

    agents_positions = env.unwrapped.grid.get_agents_xy() # type: ignore
    targets = env.unwrapped.grid.get_targets_xy() # type: ignore

    print(f"  - Posizioni agenti: {agents_positions}")
    print(f"  - Target: {targets}\n\n\n")
        
    agents_positions = [(x-4, y-4) for x, y in env.unwrapped.grid.get_agents_xy()] # type: ignore
    targets = [(x-4, y-4) for x, y in env.unwrapped.grid.get_targets_xy()] # type: ignore
    
    
    
    print(f"  - Posizioni agenti: {agents_positions}")
    print(f"  - Target: {targets}\n\n\n")

    starts_goals = []
    for i in range(len(agents_positions)):
        start_pos = agents_positions[i] 
        target_pos = targets[i]
        
        starts_goals.append({
            # 'start_px': int(start_pos[1] + 1),  # col -> x
            # 'start_py': int(start_pos[0] + 1),  # row -> y  
            # 'goal_px': int(target_pos[1] + 1),
            # 'goal_py': int(target_pos[0] + 1)
            'start_px': int(start_pos[1]),  # col -> x
            'start_py': int(start_pos[0]),  # row -> y
            'goal_px': int(target_pos[1]),  # col -> x
            'goal_py': int(target_pos[0]),  # row -> y
        })

    env.close()
    return {
        'grid': grid,
        'starts_goals': starts_goals,
        'num_agents': len(starts_goals)
    }


def main():
    parser = argparse.ArgumentParser(description='Pogema -> Flatland converter')
    parser.add_argument('--num-agents', type=int, default=4, help='Numero di agenti')
    parser.add_argument('--grid-size', type=int, default=10, help='Dimensione griglia')
    parser.add_argument('--seed', type=int, default=3, help='Seed per riproducibilità')
    parser.add_argument('--out', default='src/mapf_evaluation/flatland_worlds/converted', help='Output directory')
    parser.add_argument('--name', default='pogema_map', help='Map base name')
    parser.add_argument('--resolution', type=float, default=0.05, help='meters per cell')
    parser.add_argument('--min-size', type=int, default=500, help='Minimum output map size (upscale if smaller)')
    parser.add_argument('--use-config', default=True, help='Usa configurazione predefinita')
 
    
    args = parser.parse_args()

    print("=== POGEMA Converter ===")
    
    # Crea config e converti
    config = create_warehouse_config(
        num_agents=args.num_agents,
        size=args.grid_size, 
        seed=args.seed
    )
    
    grid_path = Path(__file__).parent.parent.parent / 'benchmarks' / 'test2.grid' if not args.use_config else None
    print(f"Using grid from: {grid_path}")

    result = convert_pogema_from_config(config, args.out, args.name, args.resolution, path=grid_path)
    out_dir = Path(args.out)
    
    # Salva griglia originale come PGM
    grid = result['grid']
    save_pgm(grid, out_dir / f"{args.name}.pgm")
    
    # Calcola scaling se necessario
    h, w = grid.shape
    scale = 1
    if max(w, h) < args.min_size:
        scale = int((args.min_size + max(w, h) - 1) // max(w, h))
        
        # Upscale PGM
        img = Image.fromarray(grid, mode='L')
        new_w, new_h = w * scale, h * scale
        img_up = img.resize((new_w, new_h), resample=Image.NEAREST) # type: ignore
        img_up.save(out_dir / f"{args.name}.pgm")
        print(f"Upscaled map from {w}x{h} to {new_w}x{new_h} (scale={scale})")
    
    # Scala coordinate se necessario
    starts_goals = result['starts_goals']
    if scale > 1:
        starts_goals_scaled = []
        for sg in starts_goals:
            starts_goals_scaled.append({
                'start_px': sg['start_px'] * scale,
                'start_py': sg['start_py'] * scale,
                'goal_px': sg['goal_px'] * scale,
                'goal_py': sg['goal_py'] * scale
            })
        starts_goals = starts_goals_scaled
    
    # Scrivi tutti i file di output
    
    # Crea grafo con nodi centrati
    id_map, nodes = write_map_graph_scaled_centered(result['grid'], out_dir, args.resolution, scale)
    
    # Salva starts_goals.json
    with open(out_dir / 'start_goals.json', 'w') as f:
        json.dump(starts_goals, f, indent=2)
    
    # Crea robots_origin.json e robots_goal.json
    robots_origin = {}
    robots_goal = {}
    
    # Mappa i nodi del grafo per una ricerca efficiente
    node_map = {node['id']: node for node in nodes}
    
    for idx, sg in enumerate(starts_goals):
        rid = f"robot{idx+1}"
        
        # Recupera le coordinate logiche originali dalle posizioni in pixel
        orig_sy = sg['start_py'] // scale
        orig_sx = sg['start_px'] // scale
        orig_gy = sg['goal_py'] // scale  
        orig_gx = sg['goal_px'] // scale
        
        # Trova il nodo del grafo corrispondente alle coordinate logiche
        origin_node_id = id_map.get((orig_sy, orig_sx))
        goal_node_id = id_map.get((orig_gy, orig_gx))
        
        # Se i nodi non vengono trovati (ad esempio, le posizioni sono su un ostacolo),
        # potresti voler gestire questo caso, ma per ora assumiamo che siano sempre validi.
        if origin_node_id is None or goal_node_id is None:
            print(f"WARNING: Node not found for robot {rid}. Start: ({orig_sy}, {orig_sx}), Goal: ({orig_gy}, {orig_gx})")
            continue
        
        # Usa le coordinate pixel del centro del nodo per i file JSON
        origin_node = node_map[origin_node_id]
        goal_node = node_map[goal_node_id]
        
        inverted_py = new_h - 1 - origin_node['pixel_i']
        inverted_gy = new_h - 1 - goal_node['pixel_i']

        sx = float(origin_node['pixel_j']) * args.resolution + args.resolution / 2.0
        sy = float(inverted_py) * args.resolution + args.resolution / 2.0
        gx = float(goal_node['pixel_j']) * args.resolution + args.resolution / 2.0
        gy = float(inverted_gy) * args.resolution + args.resolution / 2.0

        
        robots_origin[rid] = [sx, sy, 0.0, origin_node_id]
        robots_goal[rid] = [gx, gy, 0.0, goal_node_id]
        
        
    print("Type of starts_goals:", type(starts_goals))
    print("Starts_goals content:", starts_goals)
    print("Type of robots_origin:", type(robots_origin))
    print("Robots_origin content:", robots_origin)

    write_map_yaml(args.name, args.resolution, out_dir)
    write_world_yaml(args.name, robots_origin, out_dir, args.resolution)
    
    with open(out_dir / 'robots_origin.json', 'w') as f:
        json.dump(robots_origin, f, indent=2)
        
    with open(out_dir / 'robots_goal.json', 'w') as f:
        json.dump(robots_goal, f, indent=2)
    
    print(f"\nConversione completata!")
    print(f"Agenti: {result['num_agents']}")
    print(f"Griglia: {result['grid'].shape}")
    if scale > 1:
        print(f"Scalato di fattore: {scale}")
    print(f"Files in: {out_dir.absolute()}")


if __name__ == '__main__':
    main()
