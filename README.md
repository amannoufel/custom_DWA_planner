# Custom DWA Local Planner for ROS2 Humble

This package implements a custom Dynamic Window Approach (DWA) local planner for TurtleBot3 from scratch.

## Prerequisites

- ROS2 Humble
- Gazebo
- TurtleBot3 Packages (`turtlebot3_gazebo`, `turtlebot3_description`)

## Setup

1.  **Clone/Copy the package** into your ROS2 workspace `src` folder:
    ```bash
    mkdir -p ~/ros2_ws/src
    # Copy this folder to ~/ros2_ws/src/custom_dwa_planner
    ```

2.  **Build the package**:
    ```bash
    cd ~/ros2_ws
    colcon build --packages-select custom_dwa_planner
    source install/setup.bash
    ```

## Running the Planner

1.  **Launch TurtleBot3 Simulation** (in a separate terminal):
    ```bash
    export TURTLEBOT3_MODEL=burger
    ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
    ```

2.  **Launch RViz** (optional but recommended for visualization):
    ```bash
    ros2 run rviz2 rviz2
    ```
    *   Add a **RobotModel** display.
    *   Add a **LaserScan** display (topic `/scan`).
    *   Add a **MarkerArray** display (topic `/dwa_trajectories`).
    *   Set Fixed Frame to `odom`.

3.  **Run the DWA Planner**:
    ```bash
    ros2 launch custom_dwa_planner dwa_planner_launch.py
    ```

4.  **Send a Goal**:
    *   In RViz, use the **2D Goal Pose** tool to click a destination on the map.
    *   The robot should navigate to the goal while avoiding obstacles.

## Parameters

You can adjust parameters in `launch/dwa_planner_launch.py`:
- `max_speed`: Maximum linear speed (m/s)
- `predict_time`: How far into the future to predict (s)
- `obstacle_cost_gain`: Weight for obstacle avoidance
- `to_goal_cost_gain`: Weight for heading to goal
- `dist_cost_gain`: Weight for distance to goal
- `speed_cost_gain`: Weight for maximizing speed
- `smoothness_cost_gain`: Weight for minimizing angular velocity (smoother paths)
