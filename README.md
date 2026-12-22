# Humanoid Robot ROS 2 Simulation (`humanoid_sim`)

A ROS 2 Jazzy simulation package for a full-scale humanoid robot designed for autonomous navigation, obstacle avoidance, and balance monitoring.

## Project Structure
- `urdf/humanoid.urdf.xacro`: Robot kinematic and visual description.
- `scripts/robot_brain.py`: Main control and IMU balance monitoring node.
- `scripts/street_sim.py`: Simulated street environment with dynamic obstacles and visualization markers.
- `test.rviz`: Pre-configured RViz layout (`odom`, `MarkerArray`, `Path`, `LaserScan`).

## Prerequisites
- Ubuntu 24.04 (WSL2 or native)
- ROS 2 Jazzy
- `ros-jazzy-urdf-tutorial`

## Build & Run
```bash
cd ~/humanoid_ws
colcon build --packages-select humanoid_sim
source install/setup.bash
