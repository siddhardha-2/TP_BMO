# TP-BMO Multi-TurtleBot Light Source Localization (ROS 2 Jazzy + Gazebo Harmonic)

A complete **ROS 2 Jazzy** and **Gazebo Harmonic 8.11** workspace implementing **TP-BMO** (Territorial Perching Butterfly Mating Optimization) with **6 TurtleBots** in a **6 × 6 m** walled arena, including a custom C++ Gazebo Harmonic LDR Light Intensity Sensor plugin.

## Packages

| Package | Description |
|---|---|
| `src/tpbmo_gz_plugins` | Custom C++ Gazebo Harmonic plugin (`liblight_intensity_plugin.so`) mounted on each TurtleBot's `light_sensor_link` dome. Publishes Lorentzian/Gaussian/3D inverse-square light intensity (`/model/<robot>/light_intensity`) and world-frame sensor pose (`/model/<robot>/world_odom`). |
| `src/tpbmo_description` | Burger-class TurtleBot SDF/Xacro model (`turtlebot_bfly.sdf.xacro`) with mounted LDR light sensor, 2 cm chassis ground clearance, frictionless ball casters, and two standalone 6 × 6 m Gazebo Harmonic worlds: `worlds/arena_6x6_single.sdf` (single source) and `worlds/arena_6x6_dual.sdf` (dual/multi-source). |
| `src/tpbmo_swarm` | Exact TP-BMO math engine (`tpbmo_math.py`), closed-loop ROS 2 controller (`tpbmo_controller.py`), dedicated launch files (`single_source.launch.py`, `dual_source.launch.py`, plus shared `tpbmo_sim.launch.py`), multimodal TP-BMO test suite runner (`run_benchmarks.py`), and plotting generator (`generate_plots.py`). |

## Results & Graphs

See [`results/REPORT.md`](results/REPORT.md) for the full report, logs, and figures.

- **Single source (Gazebo 6 × 6 m, 6 TurtleBots):** `1/1` peak found (first within `ε = 0.10 m` at iteration 28), **`tb_4` landed at `(1.198, 0.801)` — `2.09 mm` error**, `1` true / `0` dup / `0` false, `1.19` local msgs/robot/iteration.
- **Dual source (Gazebo 6 × 6 m, 6 TurtleBots):** `2/2` peaks found (`source_B`: it 15, **`16.6 mm`**; `source_A`: it 24, **`4.7 mm`**), mean error **`10.7 mm`**, `0.83` local msgs/robot/iteration, 2 spares cleanly retired.
- **Multimodal test suite (TP-BMO):** `f1` 100%, `f2` 100%, `f3` 100%, `f4 (m=2,3,4)` 97.8% / 97.0% / 95.1%, 1-source 6 × 6 m (`N=3,5,6,10,20`) 100%.

### Directories
- `results/gazebo_single_tpbmo/` — full per-robot & swarm CSV/JSON logs (`robot_movements.csv`, `tb_0_log.csv`–`tb_5_log.csv`, `iterations_summary.csv`, `declared_sources.csv`, `run_metadata.json`)
- `results/gazebo_dual_tpbmo/` — full per-robot & swarm CSV/JSON logs for the dual-source run
- `results/tpbmo_tests.json` — TP-BMO results across multimodal & 1-source test functions
- `results/figures/` — all 11 generated convergence, trajectory, role, territory, snapshot, and movement plots

## Quick Start

```bash
colcon build --symlink-install
source install/setup.bash

# Single light source world (arena_6x6_single.sdf) in Gazebo Harmonic GUI
ros2 launch tpbmo_swarm single_source.launch.py

# Dual / multi-source world (arena_6x6_dual.sdf) in Gazebo Harmonic GUI
ros2 launch tpbmo_swarm dual_source.launch.py

# Headless fast runs (optional)
ros2 launch tpbmo_swarm single_source.launch.py headless:=true fast_sim:=true auto_shutdown:=true
ros2 launch tpbmo_swarm dual_source.launch.py headless:=true fast_sim:=true auto_shutdown:=true

# Run TP-BMO test suite & regenerate all plots
ros2 run tpbmo_swarm run_benchmarks $PWD/results/tpbmo_tests.json
ros2 run tpbmo_swarm generate_plots $PWD/results
```
