# TP-BMO Multi-TurtleBot Light Source Localization — Detailed Report

**Environment:** ROS 2 Jazzy + Gazebo Harmonic 8.11.0 (Ubuntu 24.04.4 LTS)  
**Workspace:** `/home/siddhardha/Music/TP_BMO_WS`  
**Swarm:** 6 TurtleBot3 Burger-class robots (`tb_0`–`tb_5`) with custom C++ Gazebo Harmonic LDR Light Intensity Sensor Plugin  
**Arena:** 6 × 6 m walled environment (`[-3.0, 3.0]²`)  
**Algorithm:** **TP-BMO** (Territorial Perching Butterfly Mating Optimization) — *no normal BMO baseline comparison, matching the user's request.*

---

## 1. ROS 2 Workspace & Architecture

| Package | Type | Purpose |
|---|---|---|
| `tpbmo_gz_plugins` | `ament_cmake` (C++) | Custom Gazebo Harmonic system plugin `liblight_intensity_plugin.so` mounted on each TurtleBot's `light_sensor_link` dome. Evaluates light intensity `I(x) = Σ I₀ / (1 + ‖x - s‖² / a²)` (also supports Gaussian & 3D inverse-square, configurable noise) and publishes `/model/<robot>/light_intensity` (`gz::msgs::Double`) plus exact world sensor pose `/model/<robot>/world_odom` (`gz::msgs::Odometry`). |
| `tpbmo_description` | `ament_cmake` | TurtleBot model `models/turtlebot_bfly/turtlebot_bfly.sdf.xacro` (2-tier Burger-class chassis with 2 cm ground clearance, frictionless ball casters, `DiffDrive`, `JointStatePublisher`, `PosePublisher`, top-mounted LDR dome + `LightIntensityPlugin`) and parameterized 6 × 6 m Gazebo world `worlds/arena_6x6.sdf.xacro` (single & dual glowing light sources, 1 m floor grid, perimeter walls). |
| `tpbmo_swarm` | `ament_python` | Exact TP-BMO implementation (`tpbmo_math.py`), closed-loop ROS 2 controller (`tpbmo_controller.py`), launch file (`tpbmo_sim.launch.py`), TP-BMO-only BMO-paper test suite (`run_benchmarks.py`), and plotting suite (`generate_plots.py`). |

### Key Physics & Sensor Verification
During initial Gazebo testing, `d_pos` (logged pose distance to light source) vs `d_light` (distance inverted from the live C++ `LightIntensityPlugin` reading) caught wheel-slip odometry drift and chassis drag. After:
1. Lifting `base_collision` 2 cm clear of the floor and configuring frictionless ball casters, and
2. Publishing true world-frame sensor pose (`/model/<robot>/world_odom`) from `LightIntensityPlugin`,

the discrepancy between physical robot pose and live light sensor reading dropped to **`0.00000–0.00006 m`**.

---

## 2. Implemented TP-BMO Equations

Every phase follows the provided `TP-BMO_slides.pdf`, `TP_BMO_algorithm.md`, and `tpbmo.py`:

1. **UV Update (BMO Eq. 1):**  
   `UV_i(t) = max{ 0, b_1 · UV_i(t - 1) + b_2 · f(x_i(t)) }`
2. **Territory Definition:**  
   `T_i(t) = { j ≠ i : ‖x_j(t) - x_i(t)‖ < r_i(t) }`, `r_i(0) = r_0`
3. **Claimed Sources (Shadow & Turn-Away):**  
   For confirmed source perch `p_s`: `UV_j = 0` if `‖x_j - p_s‖ < 2 R_c`; switch to `LEAVE` if `< R_c`; retire (`LANDED`) after `k_ret = 3` turn-aways.
4. **Local UV Sharing (BMO Eq. 2):**  
   `UV_{j→i} = UV_j · d_{ji}^{-1} / Σ_{k ∈ T_j} d_{jk}^{-1}`, `i ∈ T_j`
5. **l-Mate & Role Selection (BMO Eq. 3 + Perching Rule):**  
   `H_i = { j : i ∈ T_j }`, `B_i = { j ∈ H_i : UV_j > UV_i }`, `m_i = argmax_{j ∈ B_i} UV_{j→i}`  
   - `B_i ≠ ∅` → `FOLLOW m_i`  
   - `B_i = ∅, H_i ≠ ∅, UV_i > 0` → `PERCH` (halt)  
   - `H_i = ∅` → `SEARCH` (run-and-tumble uphill)
6. **Adaptive Territory Radius:**  
   `r_i ← r_i(1 + c_r)` if `n_i < θ`; `r_i ← r_i(1 - c_r)` if `n_i > θ`; clipped to `[r_min, r_max]` (`θ = 2, c_r = 0.30`).
7. **Confirmation, Compass Probe & Landing:**  
   After `K = 5` consecutive iterations as a perch with followers (or flat lone searcher), switch to `SOURCE` (UV-dark, claims `R_c`, releases followers to `LEAVE`). Probe out-and-back along `±e_1, ±e_2` starting at `σ = B_s` (double up to `B_s` on improvement; halve after all `2d` directions fail); **`LANDED` when `σ < 0.02 B_s`**. Duplicate sources within `R_c` resolve by releasing the weaker source.

---

## 3. Gazebo Harmonic 6 × 6 m Single-Source Experiment (6 TurtleBots)

**Log directory:** `results/gazebo_single_tpbmo/`  
**Source:** `source_A` at `(1.20, 0.80)`, `I₀ = 1.0`, `a = 0.50`, capture radius `ε = 0.10 m`  
**TP-BMO parameters:** `B_s = 0.22 m`, `b₁ = 0.0`, `b₂ = 1.0`, `r₀ = 1.50 m` (`0.25 W`), `r_max = 6.00 m`, `θ = 2`, `c_r = 0.30`, `K = 5`, `σ_min = 0.0044 m`

### Overall Results
| Metric | Value |
|---|---:|
| Iterations run | 100 |
| Simulated elapsed time | 471.64 s |
| Sources localized (within `ε = 0.10 m`) | **1 / 1 (100%)** |
| First iteration reaching `ε = 0.10 m` | **Iteration 28** |
| Final peak distance error | **0.002085 m (2.09 mm)** |
| Max light intensity sensed | **0.999983** (≈ 1.0000) |
| Declared (landed) sources | **1 true / 0 duplicate / 0 false** |
| Landed source coordinate | **`(1.197963, 0.801083)`** (error **2.31 mm**) |
| Estimate jitter (last 20% of iterations) | 0.011605 m |
| Total UV/beacon messages | 721 |
| **Messages per robot per iteration** | **1.1898** |
| Total sensor readings | 605 |
| Mean distance driven per robot | 16.54 m (2.76 arena widths) |

### Per-TurtleBot Movement Log Summary
| Robot | Start `(x, y)` | Final `(x, y)` | Final Light `f(x)` | Final Role | Source? | Distance (m) | Total Msgs Recv | Final Dist to Peak (m) |
|---|---|---|---|---|---|---:|---:|---:|
| `tb_0` | `(-2.10, -1.60)` | `(-0.338, -1.086)` | 0.040483 | `leave` | No | 19.85 | 162 | 2.434 |
| `tb_1` | `(-1.85, +1.45)` | `(-1.626, +1.152)` | 0.029906 | `source` | Yes (candidate) | 17.71 | 165 | 2.848 |
| `tb_2` | `(+0.15, -2.05)` | `(+1.185, -2.248)` | 0.026210 | `search` | No | 17.24 | 64 | 3.048 |
| `tb_3` | `(-0.45, +0.35)` | `(-2.285, +1.916)` | 0.018324 | `leave` | No | 17.22 | 204 | 3.660 |
| **`tb_4`** | **`(+2.10, -1.35)`** | **`(+1.198, +0.801)`** | **0.999983** | **`landed`** | **Yes (true)** | **9.86** | **11** | **0.002085** |
| `tb_5` | `(+1.85, +2.10)` | `(+1.458, -2.073)` | 0.029179 | `leave` | No | 17.36 | 115 | 2.884 |

Full per-iteration CSV logs are stored in:
- `results/gazebo_single_tpbmo/robot_movements.csv` (all 6 robots combined)
- `results/gazebo_single_tpbmo/tb_0_log.csv` … `tb_5_log.csv` (individual robot logs)
- `results/gazebo_single_tpbmo/iterations_summary.csv`
- `results/gazebo_single_tpbmo/declared_sources.csv`
- `results/gazebo_single_tpbmo/run_metadata.json`

---

## 4. Gazebo Harmonic 6 × 6 m Dual-Source Experiment (6 TurtleBots, Live GUI)

**Log directory:** `results/gazebo_dual_tpbmo/`  
**Sources:** `source_A` at `(1.40, 1.20)` (`I₀ = 1.0, a = 0.55`) and `source_B` at `(-1.30, -1.10)` (`I₀ = 0.85, a = 0.55`), capture radius `ε = 0.12 m`  
**TP-BMO parameters:** `B_s = 0.22 m`, `r₀ = 1.32 m` (`0.22 W`), `r_max = 2.16 m` (`0.36 W`), `θ = 2`, `c_r = 0.30`, `K = 5`, `σ_min = 0.0044 m`

| Metric | Value |
|---|---:|
| Iterations run | 120 |
| Simulated elapsed time | 620.36 s |
| Sources localized (within `ε = 0.12 m`) | **2 / 2 (100%)** |
| First iteration reaching each peak | Source B: **it 15**, Source A: **it 24** |
| Final error — Source A (`tb_5`) | **0.004745 m (4.7 mm)** |
| Final error — Source B (`tb_0`) | **0.016609 m (16.6 mm)** |
| Mean final peak error (both sources) | **0.010677 m (10.7 mm)** |
| Total UV/beacon messages | 602 |
| **Messages per robot per iteration** | **0.8292** |
| Landed (retired spares) | **2 / 6 (33.3%)** (`tb_1`, `tb_3`) |
| Mean distance driven per robot | 10.87 m (1.81 arena widths) |

> **Note on landing status:** At iteration 120, both `tb_0` and `tb_5` had locked onto their respective peaks (4.7 mm and 16.6 mm) and were still executing fine-scale compass probing (`source` mode) rather than having finalized `σ < 0.0044 m` (`landed` mode), while `tb_1` and `tb_3` cleanly retired (`landed`) after 3 turn-aways.

### Per-TurtleBot Movement Log Summary (Dual Source)
| Robot | Start `(x, y)` | Final `(x, y)` | Final Light `f(x)` | Final Role | Source? | Distance (m) | Total Msgs Recv | Final Dist to Peak (m) |
|---|---|---|---|---|---|---:|---:|---:|
| **`tb_0`** | `(-2.10, -1.60)` | **`(-1.308, -1.114)`** | **0.872506** | `source` | **Yes (Source B)** | 12.06 | **5** | **0.016609** |
| `tb_1` | `(-1.85, +1.45)` | `(-0.201, -0.844)` | 0.206157 | `landed` (retired) | No | 9.13 | 66 | 1.128 |
| `tb_2` | `(+0.15, -2.05)` | `(+0.115, -0.719)` | 0.158659 | `leave` | No | 7.83 | 217 | 1.465 |
| `tb_3` | `(-0.45, +0.35)` | `(+0.201, +1.342)` | 0.202014 | `landed` (retired) | No | 13.03 | 115 | 1.207 |
| `tb_4` | `(+2.10, -1.35)` | `(+0.249, -0.640)` | 0.148572 | `leave` | No | 6.81 | 199 | 1.616 |
| **`tb_5`** | `(+1.85, +2.10)` | **`(+1.401, +1.205)`** | **1.019844** | `source` | **Yes (Source A)** | 16.35 | **0** | **0.004745** |

---

## 5. TP-BMO Results on All BMO-Paper Test Functions (No Normal BMO Baseline)

To satisfy the exact tests from the BMO paper (Jada et al., 2016) and `TP-BMO_slides.pdf` using **TP-BMO only** (`r₀ = 0.04 W`, `r_max = 0.08 W`, `θ = 2`, `c_r = 0.30`, `K = 5`, `σ_min = 0.02 B_s`, `k_ret = 3`):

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
6. `06_tpbmo_bmo_tests_results.png` — TP-BMO convergence curves, final error, communication cost, and landed % on all BMO-paper test functions and the 1-source 6 × 6 m sweep.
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

# Single light source in 6x6 m Gazebo Harmonic GUI (6 TurtleBots)
ros2 launch tpbmo_swarm tpbmo_sim.launch.py scenario:=single algorithm:=tpbmo headless:=false

# Dual light sources (A & B) in 6x6 m Gazebo Harmonic GUI (6 TurtleBots)
ros2 launch tpbmo_swarm tpbmo_sim.launch.py scenario:=dual algorithm:=tpbmo headless:=false

# Headless fast run + regenerate graphs
ros2 launch tpbmo_swarm tpbmo_sim.launch.py scenario:=single algorithm:=tpbmo headless:=true fast_sim:=true max_iters:=100 log_dir:=$PWD/results/gazebo_single_tpbmo
ros2 run tpbmo_swarm run_benchmarks $PWD/results/tpbmo_tests.json
ros2 run tpbmo_swarm generate_plots $PWD/results
```
