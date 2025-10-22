import os
from pathlib import Path

def load_maze_as_string(path: str) -> str:
    p = Path(path)
    if not p.exists():
        raise FileNotFoundError(f"Maze file not found: {p}")
    return p.read_text().strip() 



def main():
    maze_file = os.path.join(os.path.dirname(__file__), "../../benchmarks/test.grid")
    mazes = load_maze_as_string(maze_file)

    print(mazes)


if __name__ == "__main__":
    main()
