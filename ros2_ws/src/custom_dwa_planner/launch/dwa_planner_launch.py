from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='custom_dwa_planner',
            executable='dwa_planner',
            name='dwa_planner',
            output='screen',
            parameters=[
                {'use_sim_time': True},
                {'max_speed': 0.22},
                {'max_accel': 0.5},
                {'max_dyaw_rate': 2.0},
                {'max_yaw_rate': 1.0},
                {'dt': 0.1},
                {'predict_time': 2.0},
                {'to_goal_cost_gain': 0.1},
                {'dist_cost_gain': 0.5},
                {'smoothness_cost_gain': 0.1},
                {'speed_cost_gain': 4.0},
                {'obstacle_cost_gain': 1.0},
                {'robot_radius': 0.11}
            ]
        )
    ])
