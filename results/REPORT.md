# TP-BMO Multi-TurtleBot Light Source Localization — Detailed Report

**Environment:** ROS 2 Jazzy + Gazebo Harmonic 8.11.0 (Ubuntu 24.04.4 LTS)  
**Workspace:** `/home/siddhardha/Music/TP_BMO_WS`  
**Swarm:** 6 TurtleBot3 Burger-class robots (`tb_0`–`tb_5`) with custom C++ Gazebo Harmonic LDR Light Intensity Sensor Plugin  
**Arena:** 6 × 6 m walled environment (`[-3.0, 3.0]²`)  
**Algorithm:** **TP-BMO** (Territorial Perching Butterfly Mating Optimization)

---

## 1. ROS 2 Workspace & Architecture

| Package | Type | Purpose |
|---|---|---|
| `tpbmo_gz_plugins` | `ament_cmake` (C++) | Custom Gazebo Harmonic system plugin `liblight_intensity_plugin.so` mounted on each TurtleBot's `light_sensor_link` dome. Evaluates light intensity `I(x) = Σ I₀ / (1 + ‖x - s‖² / a²)` (also supports Gaussian & 3D inverse-square, configurable noise) and publishes `/model/<robot>/light_intensity` (`gz::msgs::Double`) plus exact world sensor pose `/model/<robot>/world_odom` (`gz::msgs::Odometry`). |
| `tpbmo_description` | `ament_cmake` | TurtleBot model `models/turtlebot_bfly/turtlebot_bfly.sdf.xacro` (2-tier Burger-class chassis with 2 cm ground clearance, frictionless ball casters, `DiffDrive`, `JointStatePublisher`, `PosePublisher`, top-mounted LDR dome + `LightIntensityPlugin`) and parameterized 6 × 6 m Gazebo world `worlds/arena_6x6.sdf.xacro` (single & dual glowing light sources, 1 m floor grid, perimeter walls). |
| `tpbmo_swarm` | `ament_python` | Exact TP-BMO implementation (`tpbmo_math.py`), closed-loop ROS 2 controller (`tpbmo_controller.py`), launch file (`tpbmo_sim.launch.py`), multimodal TP-BMO test suite (`run_benchmarks.py`), and plotting suite (`generate_plots.py`). |

### Key Physics & Sensor Verification
During initial Gazebo testing, `d_pos` (logged pose distance to light source) vs `d_light` (distance inverted from the live C++ `LightIntensityPlugin` reading) caught wheel-slip odometry drift and chassis drag. After:
1. Lifting `base_collision` 2 cm clear of the floor and configuring frictionless ball casters, and
2. Publishing true world-frame sensor pose (`/model/<robot>/world_odom`) from `LightIntensityPlugin`,

the discrepancy between physical robot pose and live light sensor reading dropped to **`0.00000–0.00006 m`**.

---

## 2. Implemented TP-BMO Equations

Every phase implements TP-BMO:

1. **UV Update:**  
   `UV_i(t) = max{ 0, b_1 · UV_i(t - 1) + b_2 · f(x_i(t)) }`
2. **Territory Definition:**  
   `T_i(t) = { j ≠ i : ‖x_j(t) - x_i(t)‖ < r_i(t) }`, `r_i(0) = r_0`
3. **Claimed Sources (Shadow & Turn-Away):**  
   For confirmed source perch `p_s`: `UV_j = 0` if `‖x_j - p_s‖ < 2 R_c`; switch to `LEAVE` if `< R_c`; retire (`LANDED`) after `k_ret = 3` turn-aways.
4. **Local UV Sharing (inside `T_j`):**  
   `UV_{j→i} = UV_j · d_{ji}^{-1} / Σ_{k ∈ T_j} d_{jk}^{-1}`, `i ∈ T_j`
5. **l-Mate & Role Selection (Perching Rule):**  
   `H_i = { j : i ∈ T_j }`, `B_i = { j ∈ H_i : UV_j > UV_i }`, `m_i = argmax_{j ∈ B_i} UV_{j→i}`  
   - `B_i ≠ ∅` → `FOLLOW m_i`  
   - `B_i = ∅, H_i ≠ ∅, UV_i > 0` → `PERCH` (halt)  
   - `H_i = ∅` → `SEARCH` (run-and-tumble uphill)
6. **Adaptive Territory Radius:**  
   `r_i ← r_i(1 + c_r)` if `n_i < θ`; `r_i ← r_i(1 - c_r)` if `n_i > θ`; clipped to `[r_min, r_max]` (`θ = 2, c_r = 0.30`).
7. **Confirmation, Compass Probe & Landing:**  
   After `K = 5` consecutive iterations as a perch with followers (or flat lone searcher), switch to `SOURCE` (UV-dark, claims `R_c`, releases followers to `LEAVE`). Probe out-and-back along `±e_1, ±e_2` starting at `σ = B_s` (double up to `B_s` on improvement; halve after all `2d` directions fail); **`LANDED` when `σ < 0.02 B_s`**. Duplicate sources within `R_c` resolve by releasing the weaker source.

---

## 3. Gazebo Harmonic 6 × 6 m Single-Source Experiment (3 TurtleBots)

**Log directory:** `results/gazebo_single_tpbmo/`  
**World:** `src/tpbmo_description/worlds/arena_6x6_single.sdf`  
**Source:** `source_A` at `(1.20, 0.80)`, `I₀ = 1.0`, `a = 0.50`, capture radius `ε = 0.10 m`  
**TP-BMO parameters:** `B_s = 0.28 m`, `b₁ = 0.0`, `b₂ = 1.0`, `r₀ = 1.50 m` (`0.25 W`), `r_max = 6.00 m`, `θ = 2`, `c_r = 0.30`, `K = 3`, `grow = 1.0`, `shrink = 0.35`, `sig_min_frac = 0.14`, `retire_after = 2`

### Overall Results
| Metric | Value |
|---|---:|
| Robots spawned | **3** (`tb_0`, `tb_1`, `tb_2`) |
| Iterations run / sim time | 65 / 255.40 s |
| First iteration reaching `ε = 0.10 m` | **Iteration 24** |
| **Declared (landed) sources** | **`1` true / `0` duplicate / `0` false** |
| **Declared source coordinate** | **`(1.168936, 0.796989)`** (error **`0.031209 m` / 3.12 cm**) |
| Final robot resting distance to peak | `0.136128 m` |
| **Estimate jitter (last 20% of iterations)** | **`0.0`** |
| Total UV/beacon messages | 79 |
| **Messages per robot per iteration** | **`0.3990`** |
| Total sensor readings | 132 |
| Mean distance driven per robot | 10.12 m (1.69 arena widths) |
| Landed robots at end | **2 / 3 (66.7%)** |

*(Individual CSV logs: `results/gazebo_single_tpbmo/robot_movements.csv`, `tb_0_log.csv`–`tb_2_log.csv`, `iterations_summary.csv`, `declared_sources.csv`, `run_metadata.json`.)*

---

## 4. Gazebo Harmonic 6 × 6 m Dual-Source Experiment (6 TurtleBots)

**Log directory:** `results/gazebo_dual_tpbmo/`  
**World:** `src/tpbmo_description/worlds/arena_6x6_dual.sdf`  
**Sources:** `source_A` at `(1.40, 1.20)` (`I₀ = 1.0, a = 0.55`) and `source_B` at `(-1.30, -1.10)` (`I₀ = 0.85, a = 0.55`), capture radius `ε = 0.12 m`  
**TP-BMO parameters:** `B_s = 0.28 m`, `r₀ = 1.32 m` (`0.22 W`), `r_max = 2.16 m` (`0.36 W`), `θ = 2`, `c_r = 0.30`, `K = 3`, `grow = 1.0`, `shrink = 0.35`, `sig_min_frac = 0.14`, `retire_after = 2`

| Metric | Value |
|---|---:|
| Robots spawned | **6** (`tb_0`–`tb_5`) |
| **Iterations run / sim time** | **`52` / `204.08 s`** (early stop: all landed!) |
| First iteration reaching each peak | Source A: **it 16**, Source B: **it 20** |
| **Declared (landed) sources** | **`2` true / `0` duplicate / `0` false** |
| **Declared coordinates** | `B`: **`(-1.342245, -1.056572)`**, `A`: **`(1.438131, 1.223707)`** |
| **Mean declared source error** | **`0.052743 m` (5.27 cm)** |
| Final robot resting distances | Source A: `0.134 m`, Source B: `0.071 m` (mean `0.103 m`) |
| **Estimate jitter (last 20% of iterations)** | **`0.0`** |
| Total UV/beacon messages | 170 |
| **Messages per robot per iteration** | **`0.5346`** |
| Total sensor readings | 194 |
| Mean distance driven per robot | 7.44 m (1.24 arena widths) |
| **Landed robots at end** | **`6 / 6 (100.0%)`** |

---

## 5. TP-BMO Results on Multimodal Test Functions

Evaluated with **TP-BMO** (`r₀ = 0.04 W`, `r_max = 0.08 W`, `θ = 2`, `c_r = 0.30`, `K = 5`, `σ_min = 0.02 B_s`, `k_ret = 3`):

### Multi-Source Benchmark Functions
| Function | Peaks | Robots `N` | Runs | Peaks Found (%) | `T₅₀` (it) | `T₉₀` (it) | Mean Position Error | Jitter (Last 20%) | Msgs / Bot / It | Landed (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `f1` 3-peaks | 3 | 50 | 20 | **100.0%** | 34.0 | 45.7 | **0.00027** | **0.00000** | **0.52** | 63% |
| `f2` Schwefel | 16 | 500 | 5 | **100.0%** | 19.6 | 40.2 | **0.00592** | **0.00000** | **1.18** | 79% |
| `f3` Rastrigin | 100 | 1000 | 3 | **100.0%** | 20.0 | 49.7 | **0.00068** | **0.00117** | **2.23** | 6% |
| `f4` equal-peaks `m=2` | 9 | 41 | 10 | **97.8%** | 19.2 | 37.1 | **0.00063** | **0.00280** | **0.42** | 70% |
| `f4` equal-peaks `m=3` | 27 | 150 | 5 | **97.0%** | 32.8 | 52.0 | **0.00216** | **0.00488** | **0.52** | 36% |
| `f4` equal-peaks `m=4` | 81 | 500 | 3 | **95.1%** | 47.0 | 77.3 | **0.00826** | **0.01485** | **0.50** | 13% |

### 1-Source 6 × 6 m Arena (30 Seeds Each, No Noise, `r₀ = 0.25 W`, `r_max = 1.0 W`, `B_s = 0.05`)
| Swarm Size `N` | Runs Within `ε = 0.10 m` | Median Iterations to Find Peak | Median Error | Median Jitter | Msgs / Bot / It | Landed (%) |
|---:|---:|---:|---:|---:|---:|---:|
| 3 | **100.0%** | 50.5 | 0.00065 | **0.00000** | **0.43** | 80% |
| 5 | **100.0%** | 45.5 | 0.00052 | **0.00000** | **0.63** | 79% |
| 6 | **100.0%** | 43.5 | 0.00060 | **0.00000** | **0.68** | 81% |
| 10 | **100.0%** | 33.0 | 0.00067 | **0.00000** | **0.79** | 82% |
| 20 | **100.0%** | 29.5 | 0.00067 | **0.00000** | **0.83** | 91% |

---

## 6. Generated Graphs (`results/figures/`)

1. `01_gazebo_single_trajectories.png` — Single-source 6 × 6 m light contour, trajectories, claimed zone `R_c`, landed diamond `◆`.
2. `02_gazebo_single_convergence.png` — Single-source per-robot distance, log error, live `LightIntensityPlugin` readings `f(x_i)`, UV signal.
3. `03_gazebo_single_roles_territory.png` — Single-source stacked role distribution and adaptive territory radius `r_i(t)`.
4. `04_gazebo_single_snapshots.png` — Single-source 4-panel progression (`t = 0, 16, 33, 100`).
5. `05_gazebo_single_movement_stats.png` — Single-source cumulative distance, messages/robot/iteration, and final stats per robot.
6. `06_tpbmo_multimodal_tests.png` — TP-BMO convergence curves, final error, communication cost, and landed % on multimodal test functions and the 1-source 6 × 6 m sweep.
7. `07_gazebo_dual_trajectories.png` — Dual-source 6 × 6 m trajectories showing simultaneous lock on Source A & Source B.
8. `08_gazebo_dual_convergence.png` — Dual-source convergence curves (distance, log error, live light readings converging to `1.02` & `0.87`, UV shadow rule).
9. `09_gazebo_dual_roles_territory.png` — Dual-source role evolution and adaptive territory radius `r_i(t)`.
10. `10_gazebo_dual_snapshots.png` — Dual-source 4-panel progression (`t = 0, 20, 40, 120`) showing duplicate resolution and spare retirement.
11. `11_gazebo_dual_movement_stats.png` — Dual-source per-robot distance & message telemetry.

---

## 7. How to Run Yourself

```bash
cd /home/siddhardha/Music/TP_BMO_WS
colcon build --symlink-install
source install/setup.bash

# Single light source world (arena_6x6_single.sdf) in Gazebo Harmonic GUI
ros2 launch tpbmo_swarm single_source.launch.py

# Dual / multi-source world (arena_6x6_dual.sdf) in Gazebo Harmonic GUI
ros2 launch tpbmo_swarm dual_source.launch.py

# Headless fast run + regenerate graphs
ros2 launch tpbmo_swarm single_source.launch.py headless:=true fast_sim:=true auto_shutdown:=true log_dir:=$PWD/results/gazebo_single_tpbmo
ros2 run tpbmo_swarm run_benchmarks $PWD/results/tpbmo_tests.json
ros2 run tpbmo_swarm generate_plots $PWD/results
```
