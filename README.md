# TP-BMO Multi-TurtleBot Light Source Localization (ROS 2 Jazzy + Gazebo Harmonic)

A complete **ROS 2 Jazzy** and **Gazebo Harmonic 8.11** workspace implementing **TP-BMO** (Territorial Perching Butterfly Mating Optimization) in a **6 × 6 m** walled arena, including:
- Custom C++ Gazebo Harmonic LDR Light Intensity Sensor plugin (`liblight_intensity_plugin.so`)
- Custom C++ Gazebo Harmonic Swarm Visualizer plugin (`libswarm_visualizer_plugin.so`) with **animated expanding/shrinking territory circles**, dashed `2·R_c` shadow rings, directional `FOLLOW → l-mate` arrows, color-coded 3D role orbs, floating bold robot phase labels, and a live side **TP-BMO Iteration HUD**
- Separate standalone worlds (`arena_6x6_single.sdf`, `arena_6x6_dual.sdf`) with overhead recording camera + built-in `VideoRecorder` button
- Separate launch files (`single_source.launch.py`, `dual_source.launch.py`)

## Packages

| Package | Description |
|---|---|
| `src/tpbmo_gz_plugins` | `liblight_intensity_plugin.so` (Lorentzian/Gaussian/3D inverse-square light sensor + world-frame sensor pose publisher) and `libswarm_visualizer_plugin.so` (live animated sensing circles, l-mate arrows, role orbs, floating phase labels, and side Iteration HUD in Gazebo Harmonic). |
| `src/tpbmo_description` | Burger-class TurtleBot SDF/Xacro model (`turtlebot_bfly.sdf.xacro`) with mounted LDR light sensor, 2 cm ground clearance, frictionless ball casters, and standalone 6 × 6 m worlds (`arena_6x6_single.sdf` and `arena_6x6_dual.sdf`). |
| `src/tpbmo_swarm` | Pure TP-BMO math engine (`tpbmo_math.py`), closed-loop ROS 2 controller (`tpbmo_controller.py`), dedicated launch files (`single_source.launch.py`, `dual_source.launch.py`, shared `tpbmo_sim.launch.py`), multimodal TP-BMO test suite (`run_benchmarks.py`), plot generator (`generate_plots.py`), and video renderer (`render_videos.py`). |

---

## Results & Figures

See [`results/REPORT.md`](results/REPORT.md) for full details and CSV/JSON telemetry logs (`results/gazebo_single_tpbmo/`, `results/gazebo_dual_tpbmo/`, `results/tpbmo_tests.json`).

### Summary Table (Latest Gazebo Harmonic Runs)

| Metric | Single Source (`3` TurtleBots) | Dual Source (`6` TurtleBots) |
|---|---:|---:|
| World | `arena_6x6_single.sdf` | `arena_6x6_dual.sdf` |
| **Sources found** | **`1 / 1` (100%)** | **`2 / 2` (100%)** |
| First iteration reaching `ε` | `source_A`: **it 24** | `source_A`: **it 17**, `source_B`: **it 24** |
| Iterations run / sim time | `65` / `232.54 s` | **`53` / `232.04 s`** *(all landed)* |
| **Declared sources** | **`1` true / `0` dup / `0` false** | **`2` true / `0` dup / `0` false** |
| **Declared coordinates** | `A`: `(1.168, 0.806)` | `A`: `(1.375, 1.162)`, `B`: `(-1.302, -1.076)` |
| **Mean declared source error** | **`0.0330 m` (3.30 cm)** | **`0.0344 m` (3.44 cm)** |
| Final robot resting error | `0.0411 m` (4.11 cm) | `A`: `0.0495 m`, `B`: `0.0625 m` (mean `0.0560 m`) |
| **Estimate jitter (last 20%)** | **`0.0`** | **`0.0`** |
| **Messages / robot / iteration** | **`0.379`** | **`0.457`** |
| **Landed robots at end** | **`2 / 3` (`66.7%`)** | **`6 / 6` (`100.0%`)** |

### Simulation Videos

#### Single Source (3 TurtleBots)
- Direct video file: [`results/videos/single_source_3bots.mp4`](results/videos/single_source_3bots.mp4)

<video src="results/videos/single_source_3bots.mp4" controls width="100%"></video>

#### Dual Source A & B (6 TurtleBots)
- Direct video file: [`results/videos/dual_source_6bot.mp4`](results/videos/dual_source_6bot.mp4)

<video src="results/videos/dual_source_6bot.mp4" controls width="100%"></video>

### Single-Source Figures (`3` TurtleBots)

![Single-Source Trajectories](results/figures/01_gazebo_single_trajectories.png)
![Single-Source Convergence](results/figures/02_gazebo_single_convergence.png)
![Single-Source Roles and Territory](results/figures/03_gazebo_single_roles_territory.png)
![Single-Source Step Snapshots](results/figures/04_gazebo_single_snapshots.png)
![Single-Source Movement Stats](results/figures/05_gazebo_single_movement_stats.png)

### Dual-Source Figures (`6` TurtleBots)

![Dual-Source Trajectories](results/figures/07_gazebo_dual_trajectories.png)
![Dual-Source Convergence](results/figures/08_gazebo_dual_convergence.png)
![Dual-Source Roles and Territory](results/figures/09_gazebo_dual_roles_territory.png)
![Dual-Source Step Snapshots](results/figures/10_gazebo_dual_snapshots.png)
![Dual-Source Movement Stats](results/figures/11_gazebo_dual_movement_stats.png)

### Multimodal TP-BMO Test Suite

- `f1` (3 peaks): **100%** | `f2` (16 peaks): **100%** | `f3` (100 peaks): **100%**
- `f4` (`m = 2, 3, 4`): **97.8% / 97.0% / 95.1%** | 1-source 6 × 6 m (`N = 3, 5, 6, 10, 20`): **100%**

![Multimodal TP-BMO Test Results](results/figures/06_tpbmo_multimodal_tests.png)

---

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

# Run TP-BMO multimodal test suite, regenerate all 11 plots & render videos
ros2 run tpbmo_swarm run_benchmarks $PWD/results/tpbmo_tests.json
ros2 run tpbmo_swarm generate_plots $PWD/results
python3 $PWD/src/tpbmo_swarm/tpbmo_swarm/render_videos.py
```
