# Comparative Evaluation of Navigation Algorithms
### Autonomous Mobile Robot — ROS2 Humble + Gazebo Classic 11

A unified benchmarking framework comparing **9 navigation controllers** for a differential-drive robot navigating through 4 waypoints in a cluttered 30+ obstacle simulation environment.

---

## Algorithms Implemented

| Group | Controllers |
|-------|-------------|
| **Comparison 1 — PID Family** | P, PI, PD, PID-Base, PID-ZN, PID-AutoTuned |
| **Comparison 2 — Advanced** | Fuzzy-PID, DWA, Simplified MPC |

---

## Key Results

| Controller | Time (s) | Efficiency (%) | Obstacles | Angular Var |
|------------|----------|----------------|-----------|-------------|
| P | 210.0 | 88.2 | 19 | 0.303 |
| PI | 197.0 | 92.9 | 14 | 0.304 |
| PD | 210.0 | 90.2 | 17 | 0.320 |
| PID-Base | 187.5 | 94.5 | 13 | 0.246 |
| PID-ZN | 182.6 | 95.2 | 3 | 0.324 |
| PID-AT | 180.1 | **98.6** | 3 | 0.196 |
| Fuzzy-PID | 193.0 | **98.8** | 7 | **0.094** |
| DWA | 212.9 | 96.8 | **1** | 0.135 |
| Simplified MPC | **182.4** | 97.7 | 3 | 0.177 |

**Ideal path: 74.61m**

---

## System Architecture

- **Robot:** Differential-drive, URDF model, 0.4×0.3×0.15m chassis, ~5kg
- **Sensor:** 360° LiDAR, 360 rays, 0.1–10m range, 10Hz
- **Global Planner:** A* on 126×126 occupancy grid, carrot-chasing, 2s replan
- **Safety Layer:** Reactive avoidance node, 60° front arc, 0.65m threshold
- **Logging:** 10Hz CSV logger → 15 auto-generated comparison graphs

### ROS2 Nodes

| Node | Role |
|------|------|
| `error_node` | Computes distance + heading error to waypoint |
| `pid_node` | PID control law → /pid_cmd_vel |
| `avoidance_node` | Safety override if obstacle < 0.65m |
| `global_planner_node` | A* path planning → /local_goal carrot |
| `dwa_node` | Trajectory sampling + scoring → /cmd_vel |
| `fuzzy_node` | Mamdani fuzzy inference → adaptive PID gains |
| `mpc_node` | SLSQP receding horizon optimisation |
| `logger_node` | 10Hz CSV logging of all metrics |
| `viz_node` | RViz markers, path trail, live HUD |

---

## Setup & Run

```bash
# Clone
git clone https://github.com/vikasvky07/Comparative-Evaluation-of-Navigation-Algorithms.git
cd Comparative-Evaluation-of-Navigation-Algorithms

# Install dependencies
pip install scipy numpy scikit-fuzzy --upgrade

# Build
colcon build --packages-select robot_controller robot_description
source install/setup.bash

# Required for software rendering
export LIBGL_ALWAYS_SOFTWARE=1

# Run any algorithm
ros2 launch robot_description robot_pid.launch.py run_label:=PID_base
ros2 launch robot_description robot_dwa.launch.py
ros2 launch robot_description robot_fuzzy.launch.py
ros2 launch robot_description robot_mpc.launch.py

# Generate comparison graphs (after all runs)
python3 src/robot_controller/robot_controller/plot_results.py
```

---

## Requirements

- Ubuntu 22.04
- ROS2 Humble
- Gazebo Classic 11
- Python 3.10
- scipy >= 1.17, numpy >= 2.2, scikit-fuzzy >= 0.4

---

## Paper

Submitted to **IEEE ICRM 2026** — International Conference on Robotics and Mechatronics  
Amrita Vishwa Vidyapeetham, December 2026 | IEEE Xplore + Scopus indexed

---

## Authors

**U. Sri Vikas · M. Laxmi Sravani · N. Yasaswini**  
Department of Robotics and Automation Engineering  
Amrita Vishwa Vidyapeetham, Amritapuri, India  
Supervised by **Dr. Ankur Gupta**
