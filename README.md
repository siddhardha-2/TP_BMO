# TP-BMO Multi-TurtleBot Light Source Localization (ROS 2 Jazzy + Gazebo Harmonic)

A complete **ROS 2 Jazzy**  &and **Gazebo Harmonic 8.11** workspace implementing **TP-BMO** (Territorial Perching Butterfly Mating Optimization) in a **6 × 6 m** walled arena, including:
- Custom C++ Gazebo Harmonic LDR Light Intensity Sensor plugin (`liblight_intensity_plugin.so`)
- Custom C++ Gazebo Harmonic Swarm Visualizer plugin (`libswarm_visualizer_plugin.so`) with **animated expanding/shrinking territory circles**, dashed `2·R_c` shadow rings, directional `FOLLOW → l-mate` arrows, color-coded 3D role orbs, and crisp Ogre2-compatible floating 3D phase labels
- Separate standalone worlds (`arena_6x6_single.sdf`, `arena_6x6_dual.sdf`) and separate launch files (`single_source.launch.py`, `dual_source.launch.py`)

## Packages

| Package | Description |
|---|---|
| `src/tpbmo_gz_plugins` | `liblight_intensity_plugin.so` (Lorentzian/Gaussian/3D inverse-square light sensor + world pose publisher) and `libswarm_visualizer_plugin.so` (live animated sensing circles, l-mate arrows, role orbs, and floating phase text in Gazebo Harmonic). |
| `src/tpbmo_description` | Burger-class TurtleBot SDF/Xacro model (`turtlebot_bfly.sdf.xacro`) with mounted LDR light sensor, 2 cm ground clearance, frictionless ball casters, and standalone 6 × 6 m worlds (`arena_6x6_single.sdf` and `arena_6x6_dual.sdf`) with overhead camera framing. |
| `src/tpbmo_swarm` | Pure TP-BMO math engine (`tpbmo_math.py`), closed-loop ROS 2 controller (`tpbmo_controller.py`), dedicated launch files (`single_source.launch.py`, `dual_source.launch.py`, shared `tpbmo_sim.launch.py`), multimodal TP-BMO test suite (`run_benchmarks.py`), and plot generator (`generate_plots.py`). |

## Latest Gazebo Harmonic Results (Fast-Landing TP-BMO)

See [`results/REPORT.md`](results/REPORT.md) for full details, per-robot tables, logs, and all 11 graphs.

- **Single Source (`3 TurtleBots`, `arena_6x6_single.sdf`):**
  - Declared **`1 true / 0 duplicate / 0 false`** at **`(1.169, 0.797)`** vs `(1.20, 0.80)` — **error `0.0312 m` (3.12 cm)**
  - First reached `ε = 0.10 m` at **iteration 24** | jitter **`0.0`** | **`0.399` msgs/robot/iter** | **`66.7%` landed**
- **Dual Source (`6 TurtleBots`, `arena_6x6_dual.sdf`):**
  - Declared **`2 true / 0 duplicate / 0 false`** (`A`: `(1.438, 1.224)`, `B`: `(-1.342, -1.057)`) — **mean error `0.0527 m` (5.27 cm)**
  - First found Source A at **it 16**, Source B at **it 20** | **100% of robots (`6/6`) landed in 52 iterations (204 s)** | jitter **`0.0`** | **`0.535` msgs/robot/iter**
- **Multimodal test suite (TP-BMO):** `f1` 100%, `f2` 100%, `f3` 100%, `f4 (m=2,3,4)` 97.8% / 97.0% / 95.1%, 1-source 6 × 6 m (`N=3,5,6,10,20`) 100%.

## Quick Start

```bash
colcon build --symlink-install
source install/setup.bash

# Single light source world (3 TurtleBots, Gazebo Harmonic GUI)
ros2 launch tpbmo_swarm single_source.launch.py

# Dual / multi-source world (6 TurtleBots, Gazebo Harmonic GUI)
ros2 launch tpbmo_swarm dual_source.launch.py

# Headless fast runs (optional)
ros2 launch tpbmo_swarm single_source.launch.py headless:=true fast_sim:=true auto_shutdown:=true
ros2 launch tpbmo_swarm dual_source.launch.py headless:=true fast_sim:=true auto_shutdown:=true

# Run TP-BMO multimodal test suite & regenerate all 11 plots
ros2 run tpbmo_swarm run_benchmarks $PWD/results/tpbmo_tests.json
ros2 run tpbmo_swarm generate_plots $PWD/results
```
