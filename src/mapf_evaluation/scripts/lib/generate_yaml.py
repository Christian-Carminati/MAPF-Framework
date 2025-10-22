import os


def main() -> None:
    """
    Generate a set of model files from a base input file by modifying the namespace.
    Necessary for creating multiple robots in Flatland.

    Args:
        None

    Returns:
        None
    """

    # File di input (yaml di base)
    input_file = os.path.join(os.path.dirname(__file__), "../../flatland_models/serp1_namespaced.model.yaml")
    output_dir = os.path.join(os.path.dirname(__file__), "../../flatland_models")
    os.makedirs(output_dir, exist_ok=True)

    # Leggi il file sorgente
    with open(input_file, "r") as f:
        base_content = f.read()

    # Genera 10 file modificando il namespace
    for i in range(1, 21):
        new_content = base_content.replace("robot1", f"robot{i}")
        output_path = os.path.join(output_dir, f"serp{i}_namespaced.model.yaml")
        
        with open(output_path, "w") as f:
            f.write(new_content)
        
        print(f"Creato: {output_path}")

if __name__ == "__main__":
    main()