from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
import json

def generate_launch_description():
    """
    This function generates a LaunchDescription for the MAPF evaluation.

    The LaunchDescription contains the following nodes:

    - Static TF for all remote robots
    - Nav2 for all remote robots
    - Registration node
    - ExternalPathExecutor for each remote robot

    The following arguments are available:

    - use_sim_time: use simulation time
    - world_path: path to the world.yaml file
    - num_robots: number of robots to spawn
    - start_index: start index for naming the robots
    """
    # Parametri configurabili
    use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    world_path = DeclareLaunchArgument('world_path', default_value='converted')

    num_robots = DeclareLaunchArgument('num_robots', default_value='1')
    start_index = DeclareLaunchArgument('start_index', default_value='2')

  
    # Set default values for the number of robots and the start index
    num_robots_value = 6
    start_index_value = 10

    # Generate a list of robot names based on the number of robots and start index
    # The list will contain names like "robot<start_index>", "robot<start_index+1>", etc.
    # For example, if start_index is 2 and num_robots is 3, the list will be ["robot2", "robot3", "robot4"]
    robot_names = [f'robot{i}' for i in range(start_index_value, start_index_value + num_robots_value)]


    static_tf_nodes = []
    for robot_name in robot_names:
        static_tf = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{robot_name}_static_tf',
            arguments=['0', '0', '0', '0', '0', '0', 'map', f'{robot_name}/odom']
        )
        static_tf_nodes.append(static_tf)

    # Nav2 per tutti i robot remoti
    nav2_nodes = []
    for i, robot_name in enumerate(robot_names):
        namespace = robot_name

        nav2 = TimerAction(
            period=5.0 + i * 2.0,  
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        PathJoinSubstitution([
                            FindPackageShare('mapf_evaluation'),
                            'launch',
                            'nav',
                            'bringup_launch.py'
                        ])
                    ),
                    launch_arguments={
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                        'namespace': namespace,
                        'use_namespace': 'True',
                        'autostart': 'true',
                        'params_file': PathJoinSubstitution([
                            FindPackageShare('mapf_evaluation'),
                            'params',
                            f'nav2_params_tuned.yaml'
                        ]),
                        'map': PathJoinSubstitution([
                            FindPackageShare('mapf_evaluation'),
                            'flatland_worlds',
                            LaunchConfiguration('world_path'),
                            'map.yaml'
                        ]),
                    }.items()
                )
            ]
        )
        nav2_nodes.append(nav2)

 
    registration_node = TimerAction(
        period=5.0 + 2.0 *len(robot_names), 
        actions=[
            Node(
                package='mapf_evaluation',
                executable='robot_register.py',
                name='robot_register',
                parameters=[{
                    'robot_names': robot_names,
                    'target_topic': '/graph_navigator_node/register_robots',
                    'initial_poses_file': PathJoinSubstitution([
                        FindPackageShare('mapf_evaluation'),
                        'flatland_worlds',
                        LaunchConfiguration('world_path'),
                        'robots_origin.json'
                    ]),
                    'registration_delay': 10.0,
                    'max_attempts': 5,
                    'retry_interval': 5.0
                }],
                output='screen'
            )
        ]
    )


    executor_nodes = []
    for i, robot_name in enumerate(robot_names):
        executor_node = TimerAction(
            period=8.0 + 2.0 *len(robot_names),  # Avvio dopo nav2 e registrazione
            actions=[
                Node(
                    package='mapf_evaluation',
                    executable='external_path_executor.py', 
                    name=f'{robot_name}_path_executor',
                    parameters=[{
                        'robot_name': robot_name,
                        'graph_file': PathJoinSubstitution([
                        FindPackageShare('mapf_evaluation'),
                        'flatland_worlds',
                        LaunchConfiguration('world_path'),
                        'map.graph'
                        ]),
                    }],
                    output='screen'
                )
            ]
        )
        executor_nodes.append(executor_node)

    return LaunchDescription([
        use_sim_time,
        world_path,
        num_robots,
        start_index,
        *static_tf_nodes,
        *nav2_nodes,
        registration_node,
        *executor_nodes
    ])
