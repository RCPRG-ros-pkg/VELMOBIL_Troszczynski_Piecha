import yaml
from launch_ros.actions import Node


def max_dynamic_obstacles(file_with_params: str) -> int:
    with open(file_with_params) as fwp:
        params = yaml.safe_load(fwp)['simulation_manager']['ros__parameters']
    stages = params['stages']
    return max((stages[name].get('dynamic_obstacles_num', 0) for name in params['stage_names']), default = 0)


def create_bridges_for_dynamic_obstacles(dynamic_obstacles_number: int) -> list[Node]:
    if dynamic_obstacles_number <= 0:
        return []
    return [Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='dynamic_obstacles_bridge',
            arguments=[f'/model/dynamic_obstacle_{i}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'
                       for i in range(dynamic_obstacles_number)],
            parameters=[{'use_sim_time': True}],
            output='screen',
        )]