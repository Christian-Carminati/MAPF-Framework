from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, IncludeLaunchDescription, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import TimerAction
import os

def generate_launch_description():
    """
    Returns a LaunchDescription for the Flatland MAPF evaluation.

    This LaunchDescription contains the following nodes:

    - Flatland server
    - RViz
    - Graph loader (loads the graph from file)
    - Dynamic obstacles (spawns dynamic obstacles in the environment)
    - Static TF per robot local (publishes static TFs for each robot)
    - Nav2 per robot local (runs Nav2 for each robot)
    - Graph Navigator (main coordinator)

    The following arguments are available:

    - world_path: path to the world.yaml file
    - update_rate: update rate of the Flatland simulator
    - step_size: step size of the Flatland simulator
    - show_viz: show visualization, pops the flatland_viz window and publishes visualization messages
    - viz_pub_rate: rate to publish visualization in Hz, works only when show_viz=true
    - use_sim_time: use simulation time
    - algorithm: MAPF algorithm to use
    - collect_metrics: collect metrics about the MAPF algorithm
    - num_obstacles: number of obstacles to spawn
    - min_num_robots_for_planning: minimum number of robots for planning
    - random_seed: random seed to use (-1 for random seed)
    """
    # Declare the launch arguments
    world_path = DeclareLaunchArgument('world_path', default_value='converted')
    update_rate = DeclareLaunchArgument('update_rate', default_value='100.0')
    step_size = DeclareLaunchArgument('step_size', default_value='0.01')
    show_viz = DeclareLaunchArgument('show_viz', default_value='true')
    viz_pub_rate = DeclareLaunchArgument('viz_pub_rate', default_value='30.0')
    use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    algorithm = DeclareLaunchArgument('algorithm', default_value='cbs')
    collect_metrics = DeclareLaunchArgument('collect_metrics', default_value='true')
    num_obstacles = DeclareLaunchArgument('num_obstacles', default_value='0')
    min_num_robots_for_planning = DeclareLaunchArgument('min_num_robots_for_planning', default_value='4')
    random_seed = DeclareLaunchArgument('random_seed', default_value='2')

    
    # Local robots configuration
    num_robots = 4
    local_robot_list = [f'robot{i}' for i in range(1, num_robots + 1)]
    
    # ROS logging format
    rosconsole_format = SetEnvironmentVariable(
        'ROSCONSOLE_FORMAT',
        value='[${severity} ${time} ${logger}]: ${message}'
    )
    
    # Flatland server
    flatland_server = Node(
        package='flatland_server',
        executable='flatland_server',
        name='flatland_server',
        output='screen',
        parameters=[{
            'world_path': PathJoinSubstitution([
                FindPackageShare('mapf_evaluation'),
                'flatland_worlds',
                LaunchConfiguration('world_path'),
                'world.yaml'
            ]),
            'update_rate': LaunchConfiguration('update_rate'),
            'step_size': LaunchConfiguration('step_size'),
            'show_viz': LaunchConfiguration('show_viz'),
            'viz_pub_rate': LaunchConfiguration('viz_pub_rate'),
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }],
    )

    # RViz
    rviz_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('mapf_evaluation'),
            'launch',
            'rviz.launch.xml'
        ]),
        launch_arguments={
            'rviz_config': PathJoinSubstitution([
                FindPackageShare('mapf_evaluation'),
                'rviz',
                'robot_navigation.rviz'
            ]),
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }.items()
    )
    
    # Graph loader
    graph_loader_node = Node(
        package='mapf_evaluation',
        executable='graph_loader_node.py',
        name='graph_loader_node',
        output='screen',
        parameters=[{
            'graph_file': PathJoinSubstitution([
                FindPackageShare('mapf_evaluation'),
                'flatland_worlds',
                LaunchConfiguration('world_path'),
                'map.graph'
            ]),
            'path': PathJoinSubstitution([
                FindPackageShare('mapf_evaluation'),
                'flatland_worlds',
                LaunchConfiguration('world_path')
            ])
        }]
    )
    
    # Dynamic obstacles
    dynamic_obstacles_node = TimerAction(
        period=4.0, 
        actions=[
            Node(
                package='mapf_evaluation',
                executable='dynamics_obstacles.py',
                name='dynamics_obstacles',
                output='screen',
                parameters=[{
                    'num_obstacles': LaunchConfiguration('num_obstacles'), 
                    'obstacle_model_file': PathJoinSubstitution([
                        FindPackageShare('mapf_evaluation'),
                        'flatland_models',
                        'dynamic_obstacle.model.yaml'
                    ]),
                    'map_yaml_file': PathJoinSubstitution([
                        FindPackageShare('mapf_evaluation'),
                        'flatland_worlds',
                        LaunchConfiguration('world_path'),
                        'map.yaml'
                    ]),
                    'obstacle_speed_range': [0.1, 0.3],
                    'path_change_probability': 0.02,
                    'update_frequency': 3.0,
                    'random_seed': LaunchConfiguration('random_seed'),
                    'use_sim_time': LaunchConfiguration('use_sim_time')
                }]
            )
        ]
    )

    # Static TF local robots
    static_tf_nodes = []
    for robot_name in local_robot_list:
        static_tf = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{robot_name}_static_tf',
            arguments=['0', '0', '0', '0', '0', '0', 'map', f'{robot_name}/odom']
        )
        static_tf_nodes.append(static_tf)

    # Nav2 local robots
    local_robot_nav_nodes = []
    for i, robot_name in enumerate(local_robot_list):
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
        local_robot_nav_nodes.append(nav2)

    # Graph Navigator (main coordinator)
    graph_navigator_node = TimerAction(
        period=8.0 + len(local_robot_list) * 3.0,
        actions=[
           Node(
                package='mapf_evaluation',
                executable='graph_navigator_node.py',  
                name='graph_navigator_node',
                output='screen',
                parameters=[{
                    'robot_names': local_robot_list,
                    'graph_file': PathJoinSubstitution([
                        FindPackageShare('mapf_evaluation'),
                        'flatland_worlds',
                        LaunchConfiguration('world_path'),
                        'map.graph'
                    ]),
                    'initial_poses_file': PathJoinSubstitution([
                        FindPackageShare('mapf_evaluation'),
                        'flatland_worlds',
                        LaunchConfiguration('world_path'),
                        'robots_origin.json'
                    ]),
                    'goals_file': PathJoinSubstitution([
                        FindPackageShare('mapf_evaluation'),
                        'flatland_worlds',
                        LaunchConfiguration('world_path'),
                        'robots_goal.json'
                    ]),
                    'algorithm': LaunchConfiguration('algorithm'),
                    'accept_additional_robots': True,                      
                    'replanning_interval': 5.0,
                    'min_num_robots_for_planning': LaunchConfiguration('min_num_robots_for_planning'),
                    'collect_metrics': LaunchConfiguration('collect_metrics'),
                    'world_path': LaunchConfiguration('world_path'),
                }]
            )
        ]
    )

    return LaunchDescription([
        rosconsole_format,
        use_sim_time,
        world_path,
        update_rate,
        step_size,
        show_viz,
        viz_pub_rate,
        algorithm,
        collect_metrics,
        flatland_server,
        rviz_launch,
        graph_loader_node,
        dynamic_obstacles_node,
        *static_tf_nodes,  
        *local_robot_nav_nodes, 
        graph_navigator_node,
        num_obstacles,
        min_num_robots_for_planning,
        random_seed
    ])
