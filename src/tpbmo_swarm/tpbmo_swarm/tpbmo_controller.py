#!/usr/bin/env python3
"""Closed-loop ROS 2 Jazzy controller for 6 TurtleBots running TP-BMO in Gazebo Harmonic.

Subscribes per robot (bridged from Gazebo Harmonic):
  /<robot>/light_intensity  (std_msgs/msg/Float64)   <- custom C++ LightIntensityPlugin
  /<robot>/odom             (nav_msgs/msg/Odometry)  <- gz-sim-diff-drive-system

Publishes per robot:
  /<robot>/cmd_vel          (geometry_msgs/msg/Twist) -> gz-sim-diff-drive-system
  /<robot>/status           (std_msgs/msg/String)     -> JSON state telemetry

Logs every robot's movement, sensor reading, UV, role, territory radius, mate,
and convergence metrics to CSV and JSON files in `log_dir`.
"""

from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String
import yaml

from tpbmo_swarm.tpbmo_math import (
    LANDED,
    MODE_NAMES,
    SOURCE,
    TPBMOEngine,
)


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class RobotState:
    def __init__(self, idx: int, name: str, spawn_pose: Tuple[float, float, float]):
        self.idx = idx
        self.name = name
        self.spawn_x, self.spawn_y, self.spawn_yaw = spawn_pose
        self.odom_ready = False
        self.light_ready = False
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.x = self.spawn_x
        self.y = self.spawn_y
        self.yaw = self.spawn_yaw
        self.light = 0.0
        self.light_time = 0.0
        self.cum_dist = 0.0
        self.prev_logged_x = self.spawn_x
        self.prev_logged_y = self.spawn_y


class TPBMOController(Node):
    def __init__(self):
        super().__init__('tpbmo_controller')

        self.declare_parameter('config_file', '')
        self.declare_parameter('scenario', 'single')
        self.declare_parameter('max_iters', 110)
        self.declare_parameter('seed', 42)
        self.declare_parameter('log_dir', '/home/siddhardha/Music/TP_BMO_WS/results/latest')
        self.declare_parameter('n_robots', -1)
        self.declare_parameter('early_stop_after_landed', 5)
        self.declare_parameter('max_linear_vel', 0.45)
        self.declare_parameter('max_angular_vel', 3.0)
        self.declare_parameter('step_timeout_sec', 8.0)
        self.declare_parameter('settle_sec', 0.16)
        self.declare_parameter('r0_frac', -1.0)
        self.declare_parameter('rmax_frac', -1.0)
        self.declare_parameter('step_override', -1.0)
        self.declare_parameter('noise_stddev', 0.0)

        cfg_path = self.get_parameter('config_file').get_parameter_value().string_value
        self.scenario_name = self.get_parameter('scenario').get_parameter_value().string_value
        self.max_iters = int(self.get_parameter('max_iters').get_parameter_value().integer_value)
        self.seed = int(self.get_parameter('seed').get_parameter_value().integer_value)
        self.log_dir = Path(self.get_parameter('log_dir').get_parameter_value().string_value)
        n_robots_ovr = int(self.get_parameter('n_robots').get_parameter_value().integer_value)
        self.early_stop_after = int(
            self.get_parameter('early_stop_after_landed').get_parameter_value().integer_value
        )
        self.max_lin = float(self.get_parameter('max_linear_vel').get_parameter_value().double_value)
        self.max_ang = float(self.get_parameter('max_angular_vel').get_parameter_value().double_value)
        self.step_timeout = float(
            self.get_parameter('step_timeout_sec').get_parameter_value().double_value
        )
        self.settle_sec = float(self.get_parameter('settle_sec').get_parameter_value().double_value)
        r0_ovr = float(self.get_parameter('r0_frac').get_parameter_value().double_value)
        rmax_ovr = float(self.get_parameter('rmax_frac').get_parameter_value().double_value)
        step_ovr = float(self.get_parameter('step_override').get_parameter_value().double_value)
        self.noise_stddev = float(self.get_parameter('noise_stddev').get_parameter_value().double_value)

        with open(cfg_path, 'r', encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)

        arena = self.cfg['arena']
        self.arena_w = float(arena['width'])
        self.half_w = float(arena['half_width'])
        margin = float(arena['bound_margin'])
        self.lo = np.array([-self.half_w + margin, -self.half_w + margin], dtype=float)
        self.hi = np.array([self.half_w - margin, self.half_w - margin], dtype=float)

        scen_cfg = self.cfg['scenarios'][self.scenario_name]
        self.sources_cfg = scen_cfg['sources']
        self.peaks = np.array([[s['x'], s['y']] for s in self.sources_cfg], dtype=float)
        self.eps = float(scen_cfg['eps'])

        robot_cfg = self.cfg['robots']
        all_names: List[str] = list(robot_cfg['names'])
        default_poses = robot_cfg['spawn_poses']
        scen_poses = scen_cfg.get('spawn_poses', default_poses)
        default_n = int(scen_cfg.get('n_robots', len(all_names)))
        target_n = n_robots_ovr if n_robots_ovr > 0 else default_n
        target_n = max(1, min(target_n, len(all_names)))
        self.robot_names = all_names[:target_n]
        chosen_poses = scen_poses if len(scen_poses) >= target_n else default_poses
        self.spawn_poses = [tuple(map(float, p)) for p in chosen_poses[:target_n]]
        self.N = len(self.robot_names)
        self.robots: List[RobotState] = [
            RobotState(i, name, self.spawn_poses[i]) for i, name in enumerate(self.robot_names)
        ]

        # Build TP-BMO engine
        p = dict(scen_cfg['tpbmo'])
        if r0_ovr > 0:
            p['r0_frac'] = r0_ovr
        if rmax_ovr > 0:
            p['rmax_frac'] = rmax_ovr
        if step_ovr > 0:
            p['step'] = step_ovr
        self.alg_params = p
        self.engine = TPBMOEngine(
            n_robots=self.N,
            lo=self.lo,
            hi=self.hi,
            arena_width=self.arena_w,
            step=p['step'],
            b1=p['b1'],
            b2=p['b2'],
            r0_frac=p['r0_frac'],
            rmax_frac=p['rmax_frac'],
            theta=p['theta'],
            c_r=p['c_r'],
            K=p['K'],
            grow=p['grow'],
            shrink=p['shrink'],
            sig_min_frac=p['sig_min_frac'],
            retire_after=p['retire_after'],
            tumble=p['tumble'],
            seed=self.seed,
        )

        # ROS 2 publishers & subscribers
        qos_sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.cmd_pubs: List = []
        self.status_pubs: List = []
        self._subs: List = []
        self.viz_pub = self.create_publisher(String, '/tpbmo/viz', 10)
        self.last_viz_time = 0.0

        for r in self.robots:
            self.cmd_pubs.append(self.create_publisher(Twist, f'/{r.name}/cmd_vel', 10))
            self.status_pubs.append(self.create_publisher(String, f'/{r.name}/status', 10))
            self._subs.append(
                self.create_subscription(
                    Odometry,
                    f'/{r.name}/odom',
                    lambda msg, idx=r.idx: self._odom_cb(idx, msg),
                    10,
                )
            )
            self._subs.append(
                self.create_subscription(
                    Float64,
                    f'/{r.name}/light_intensity',
                    lambda msg, idx=r.idx: self._light_cb(idx, msg),
                    qos_sensor,
                )
            )

        # Also accept reliable QoS fallback on light_intensity (ros_gz_bridge uses RELIABLE)
        for r in self.robots:
            self._subs.append(
                self.create_subscription(
                    Float64,
                    f'/{r.name}/light_intensity',
                    lambda msg, idx=r.idx: self._light_cb(idx, msg),
                    10,
                )
            )

        # Prepare logging files
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self._mov_file = open(self.log_dir / 'robot_movements.csv', 'w', newline='', encoding='utf-8')
        self._mov_writer = csv.writer(self._mov_file)
        mov_header = [
            'iteration', 'sim_time', 'robot_id', 'robot_name',
            'x', 'y', 'yaw', 'target_x', 'target_y',
            'light_intensity', 'uv', 'role', 'mate_id',
            'territory_radius', 'stable_count', 'flat_count',
            'turned_count', 'is_source', 'probe_sigma',
            'step_dist', 'cumulative_dist', 'msgs_received',
            'dist_to_nearest_source',
        ]
        self._mov_writer.writerow(mov_header)

        self._per_robot_files = []
        self._per_robot_writers = []
        for r in self.robots:
            fp = open(self.log_dir / f'{r.name}_log.csv', 'w', newline='', encoding='utf-8')
            wr = csv.writer(fp)
            wr.writerow(mov_header)
            self._per_robot_files.append(fp)
            self._per_robot_writers.append(wr)

        self._sum_file = open(self.log_dir / 'iterations_summary.csv', 'w', newline='', encoding='utf-8')
        self._sum_writer = csv.writer(self._sum_file)
        self._sum_writer.writerow([
            'iteration', 'sim_time',
            'active_count', 'search_count', 'follow_count',
            'perch_count', 'source_count', 'leave_count', 'landed_count',
            'msgs_total', 'msgs_per_robot',
            'min_dist_to_peaks', 'mean_dist_to_peaks', 'max_peak_err',
            'peaks_found', 'peaks_found_frac',
            'max_light', 'mean_light', 'mean_cum_dist',
            'n_declared_sources', 'n_active_candidates',
        ])

        # State machine: WAIT_SENSORS -> COMPUTE -> MOVE -> SETTLE -> DONE
        self.phase = 'WAIT_SENSORS'
        self.iteration = 0
        self.targets = np.array([[r.x, r.y] for r in self.robots], dtype=float)
        self.step_lengths = np.zeros(self.N, dtype=float)
        self.last_res: Optional[Dict] = None
        self.move_start_time = 0.0
        self.settle_start_time = 0.0
        self.all_landed_streak = 0
        self.done = False
        self.start_sim_time: Optional[float] = None
        self.est_history: List[np.ndarray] = []
        self.peak_dist_history: List[np.ndarray] = []
        self.msgs_cum = 0
        self.sense_cum = 0
        self.peak_first_found: Dict[int, int] = {}
        self.last_light_seq = 0

        self.timer = self.create_timer(0.02, self._tick)
        self.get_logger().info(
            f'TP-BMO Controller started: scenario={self.scenario_name}, '
            f'N={self.N}, max_iters={self.max_iters}, log_dir={self.log_dir}'
        )

    def _sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_cb(self, idx: int, msg: Odometry) -> None:
        r = self.robots[idx]
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        r.odom_x = p.x
        r.odom_y = p.y
        r.odom_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)

        # True world-frame sensor pose published directly by Gazebo LightIntensityPlugin
        r.x = float(p.x)
        r.y = float(p.y)
        r.yaw = float(r.odom_yaw)
        r.odom_ready = True

    def _light_cb(self, idx: int, msg: Float64) -> None:
        r = self.robots[idx]
        r.light = float(msg.data)
        r.light_time = self._sim_now()
        r.light_ready = True

    def _stop_all(self) -> None:
        z = Twist()
        for pub in self.cmd_pubs:
            pub.publish(z)

    def _positions(self) -> np.ndarray:
        return np.array([[r.x, r.y] for r in self.robots], dtype=float)

    def _lights(self) -> np.ndarray:
        return np.array([r.light for r in self.robots], dtype=float)

    def _publish_viz(self, sim_t: float, force: bool = False) -> None:
        if self.last_res is None:
            return
        if not force and (sim_t - self.last_viz_time) < 0.06:
            return
        self.last_viz_time = sim_t
        res = self.last_res
        modes = res['mode']
        mate = res['mate']
        rad = res['r']
        stable = res['stable']
        turned = res['turned']
        is_src = res['is_src']
        sig = res['sig']
        parts = []
        for i, r in enumerate(self.robots):
            mi = int(mate[i])
            mx = self.robots[mi].x if (0 <= mi < self.N) else 0.0
            my = self.robots[mi].y if (0 <= mi < self.N) else 0.0
            parts.append(
                f"{r.idx}|{r.name}|{r.x:.4f}|{r.y:.4f}|{float(rad[i]):.4f}|"
                f"{MODE_NAMES[int(modes[i])]}|{mi}|{int(bool(is_src[i]))}|"
                f"{int(stable[i])}|{self.engine.K}|{int(turned[i])}|{self.engine.retire_after}|"
                f"{float(sig[i]):.4f}|{self.engine.Rc:.4f}|{mx:.4f}|{my:.4f}"
            )
        X = self._positions()
        eval_pts = list(X)
        decl_pts = self.engine.landed_sources()
        if len(decl_pts):
            eval_pts.extend(decl_pts)
        eval_arr = np.asarray(eval_pts, dtype=float)
        peak_dists = np.min(
            np.linalg.norm(self.peaks[:, None, :] - eval_arr[None, :, :], axis=2), axis=1
        )
        found_cnt = int(np.sum(peak_dists <= self.eps))
        landed_cnt = int(np.sum(modes == LANDED))
        best_err = float(np.min(peak_dists))
        hud = (
            f"#{self.iteration}|{self.max_iters}|{found_cnt}|{len(self.peaks)}|"
            f"{landed_cnt}|{self.N}|{int(res['msgs_total'])}|{best_err:.4f}"
        )
        msg = String()
        msg.data = ';'.join(parts) + hud
        self.viz_pub.publish(msg)

    def _log_iteration(self, sim_t: float, res: Dict, X: np.ndarray, fx: np.ndarray) -> None:
        modes = res['mode']
        uv = res['uv']
        mate = res['mate']
        rad = res['r']
        stable = res['stable']
        flat = res['flat']
        turned = res['turned']
        is_src = res['is_src']
        sig = res['sig']
        msgs_recv = res['msgs_received']
        msgs_total = res['msgs_total']
        self.msgs_cum += int(msgs_total)
        active = int(np.sum(modes != LANDED))
        self.sense_cum += active

        # Distances from each robot to nearest true peak
        dist_robot_peak = np.min(
            np.linalg.norm(X[:, None, :] - self.peaks[None, :, :], axis=2), axis=1
        )
        # Distances from each true peak to nearest robot (or finalized source perch P[i])
        eval_pts = list(X)
        decl_pts = self.engine.landed_sources()
        if len(decl_pts):
            eval_pts.extend(decl_pts)
        eval_arr = np.asarray(eval_pts, dtype=float)
        peak_dists = np.min(
            np.linalg.norm(self.peaks[:, None, :] - eval_arr[None, :, :], axis=2), axis=1
        )
        self.peak_dist_history.append(peak_dists.copy())
        found_mask = peak_dists <= self.eps
        peaks_found = int(found_mask.sum())
        for pk_idx in np.where(found_mask)[0]:
            if int(pk_idx) not in self.peak_first_found:
                self.peak_first_found[int(pk_idx)] = self.iteration

        for i, r in enumerate(self.robots):
            step_d = math.hypot(r.x - r.prev_logged_x, r.y - r.prev_logged_y)
            r.cum_dist += step_d
            r.prev_logged_x = r.x
            r.prev_logged_y = r.y
            row = [
                self.iteration,
                f'{sim_t:.4f}',
                r.idx,
                r.name,
                f'{r.x:.6f}',
                f'{r.y:.6f}',
                f'{r.yaw:.6f}',
                f'{self.targets[i, 0]:.6f}',
                f'{self.targets[i, 1]:.6f}',
                f'{fx[i]:.6f}',
                f'{uv[i]:.6f}',
                MODE_NAMES[int(modes[i])],
                int(mate[i]),
                f'{rad[i]:.6f}',
                int(stable[i]),
                int(flat[i]),
                int(turned[i]),
                int(bool(is_src[i])),
                f'{sig[i]:.6f}',
                f'{step_d:.6f}',
                f'{r.cum_dist:.6f}',
                int(msgs_recv[i]),
                f'{dist_robot_peak[i]:.6f}',
            ]
            self._mov_writer.writerow(row)
            self._per_robot_writers[i].writerow(row)

            # Publish JSON status telemetry per robot
            smsg = String()
            smsg.data = json.dumps({
                'iter': self.iteration,
                'robot': r.name,
                'x': round(r.x, 4),
                'y': round(r.y, 4),
                'light': round(float(fx[i]), 5),
                'uv': round(float(uv[i]), 5),
                'role': MODE_NAMES[int(modes[i])],
                'mate': int(mate[i]),
                'r': round(float(rad[i]), 4),
                'is_source': bool(is_src[i]),
                'sigma': round(float(sig[i]), 5),
            })
            self.status_pubs[i].publish(smsg)

        counts = [int(np.sum(modes == m)) for m in range(6)]
        n_decl = len(self.engine.landed_sources())
        n_cand = len(self.engine.active_candidates())
        mean_cum_d = float(np.mean([r.cum_dist for r in self.robots]))

        self._sum_writer.writerow([
            self.iteration,
            f'{sim_t:.4f}',
            active,
            counts[0], counts[1], counts[2], counts[3], counts[4], counts[5],
            int(msgs_total),
            f'{msgs_total / self.N:.4f}',
            f'{float(np.min(dist_robot_peak)):.6f}',
            f'{float(np.mean(dist_robot_peak)):.6f}',
            f'{float(np.max(peak_dists)):.6f}',
            peaks_found,
            f'{peaks_found / len(self.peaks):.4f}',
            f'{float(np.max(fx)):.6f}',
            f'{float(np.mean(fx)):.6f}',
            f'{mean_cum_d:.6f}',
            n_decl,
            n_cand,
        ])
        self._mov_file.flush()
        self._sum_file.flush()

    def _drive_toward_targets(self, sim_t: float) -> bool:
        """Differential-drive closed-loop step controller for all 6 TurtleBots."""
        all_done = True
        X = self._positions()
        modes = self.last_res['mode'] if self.last_res is not None else np.zeros(self.N, int)
        is_src = self.last_res['is_src'] if self.last_res is not None else np.zeros(self.N, bool)

        for i, r in enumerate(self.robots):
            cmd = Twist()
            # Allow a newly landed SOURCE robot to finish driving back onto its best perch P[i]
            if self.step_lengths[i] < 1e-4 or (modes[i] == LANDED and not is_src[i]):
                self.cmd_pubs[i].publish(cmd)
                continue

            tx, ty = float(self.targets[i, 0]), float(self.targets[i, 1])
            dx = tx - r.x
            dy = ty - r.y
            dist = math.hypot(dx, dy)

            # Adaptive tolerance so tiny compass probe steps resolve cleanly
            step_len = float(self.step_lengths[i])
            pos_tol = min(0.012, max(0.002, 0.18 * step_len))

            if dist <= pos_tol:
                self.cmd_pubs[i].publish(cmd)
                continue

            # Soft collision safety: pause forward motion if another robot is within 0.175m directly ahead
            # (exception: ultra-fine SOURCE probe stays within its claimed area)
            blocked = False
            if modes[i] != SOURCE:
                des_dir = np.array([dx / dist, dy / dist])
                for j in range(self.N):
                    if j == i:
                        continue
                    v = X[j] - X[i]
                    d_ij = float(np.linalg.norm(v))
                    if d_ij < 0.175 and d_ij > 1e-6:
                        cos_ang = float(np.dot(des_dir, v / d_ij))
                        if cos_ang > 0.65:
                            blocked = True
                            break

            if blocked:
                self.cmd_pubs[i].publish(cmd)
                all_done = False
                continue

            desired_yaw = math.atan2(dy, dx)
            yaw_err = _wrap_angle(desired_yaw - r.yaw)
            yaw_tol = 0.08 if dist > 0.03 else 0.14

            if abs(yaw_err) > yaw_tol:
                # Rotate in place cleanly first (avoids sweeping arcs & lever error)
                cmd.angular.z = float(np.clip(3.2 * yaw_err, -self.max_ang, self.max_ang))
                # Minimum turn speed to overcome static wheel friction
                if abs(cmd.angular.z) < 0.35:
                    cmd.angular.z = math.copysign(0.35, yaw_err)
                cmd.linear.x = 0.0
            else:
                v_lin = min(self.max_lin, max(0.05, 2.2 * dist))
                if dist < 0.02:
                    v_lin = min(0.10, max(0.025, 2.5 * dist))
                cmd.linear.x = float(v_lin)
                cmd.angular.z = float(np.clip(2.4 * yaw_err, -self.max_ang, self.max_ang))

            self.cmd_pubs[i].publish(cmd)
            all_done = False

        if (sim_t - self.move_start_time) >= self.step_timeout:
            self._stop_all()
            return True
        return all_done

    def _finish_run(self) -> None:
        self._stop_all()
        self.done = True
        sim_t = self._sim_now()
        elapsed = (sim_t - self.start_sim_time) if self.start_sim_time is not None else 0.0
        X = self._positions()
        peak_dists_final = np.min(
            np.linalg.norm(self.peaks[:, None, :] - X[None, :, :], axis=2), axis=1
        )
        peak_hist = np.array(self.peak_dist_history)  # (iters, P)
        n_iters = max(1, len(peak_hist))

        # Estimate jitter over last 20% of iterations
        w_start = int(0.8 * n_iters)
        jitter = float(np.mean(np.std(peak_hist[w_start:], axis=0))) if len(peak_hist[w_start:]) else 0.0

        # Declared sources evaluation
        decl = self.engine.landed_sources()
        decl_path = self.log_dir / 'declared_sources.csv'
        true_src = 0
        dup_src = 0
        false_src = 0
        matched_peaks = set()
        src_errs = []
        with open(decl_path, 'w', newline='', encoding='utf-8') as f:
            wr = csv.writer(f)
            wr.writerow(['source_idx', 'x', 'y', 'nearest_true_source', 'error_m', 'status'])
            for k, pt in enumerate(decl):
                ds = np.linalg.norm(self.peaks - pt[None, :], axis=1)
                pi = int(np.argmin(ds))
                err = float(ds[pi])
                sname = self.sources_cfg[pi]['name']
                if err <= self.eps:
                    if pi in matched_peaks:
                        status = 'duplicate'
                        dup_src += 1
                    else:
                        status = 'true'
                        true_src += 1
                        matched_peaks.add(pi)
                        src_errs.append(err)
                else:
                    status = 'false'
                    false_src += 1
                wr.writerow([k, f'{pt[0]:.6f}', f'{pt[1]:.6f}', sname, f'{err:.6f}', status])

        total_dist = float(sum(r.cum_dist for r in self.robots))
        final_modes = self.last_res['mode'] if self.last_res is not None else np.zeros(self.N, int)
        landed_frac = float(np.mean(final_modes == LANDED))

        meta = {
            'algorithm': 'tpbmo',
            'scenario': self.scenario_name,
            'arena_width': self.arena_w,
            'n_robots': self.N,
            'robot_names': self.robot_names,
            'spawn_poses': self.spawn_poses,
            'sources': self.sources_cfg,
            'eps': self.eps,
            'params': self.alg_params,
            'noise_stddev': self.noise_stddev,
            'seed': self.seed,
            'iterations_run': self.iteration,
            'sim_elapsed_sec': round(elapsed, 3),
            'peaks_found_final': int(np.sum(peak_dists_final <= self.eps)),
            'peaks_total': int(len(self.peaks)),
            'peaks_found_frac': round(float(np.mean(peak_dists_final <= self.eps)), 4),
            'peak_first_found_iter': {str(k): int(v) for k, v in self.peak_first_found.items()},
            'final_peak_errors_m': [round(float(d), 6) for d in peak_dists_final],
            'mean_final_peak_error_m': round(float(np.mean(peak_dists_final)), 6),
            'estimate_jitter_last20': round(jitter, 6),
            'msgs_total': int(self.msgs_cum),
            'msgs_per_robot_per_iter': round(float(self.msgs_cum / self.N / n_iters), 4),
            'total_sensor_readings': int(self.sense_cum),
            'total_distance_m': round(total_dist, 4),
            'mean_distance_per_robot_m': round(total_dist / self.N, 4),
            'mean_distance_arena_widths': round(total_dist / self.N / self.arena_w, 4),
            'landed_frac': round(landed_frac, 4),
            'declared_sources': {
                'count': int(len(decl)),
                'true': int(true_src),
                'duplicate': int(dup_src),
                'false': int(false_src),
                'coords': [[round(float(p[0]), 6), round(float(p[1]), 6)] for p in decl],
                'mean_true_error_m': round(float(np.mean(src_errs)), 6) if src_errs else None,
            },
        }
        with open(self.log_dir / 'run_metadata.json', 'w', encoding='utf-8') as f:
            json.dump(meta, f, indent=2)

        self._mov_file.close()
        self._sum_file.close()
        for fp in self._per_robot_files:
            fp.close()

        self.get_logger().info(
            f'=== COMPLETE [TP-BMO | {self.scenario_name}] === '
            f'iters={self.iteration}, found={meta["peaks_found_final"]}/{meta["peaks_total"]}, '
            f'mean_err={meta["mean_final_peak_error_m"]:.5f}m, '
            f'msgs/bot/it={meta["msgs_per_robot_per_iter"]:.3f}, '
            f'jitter={meta["estimate_jitter_last20"]:.5f}m, '
            f'declared={len(decl)} (true={true_src}, dup={dup_src}, false={false_src}), '
            f'landed={landed_frac * 100:.1f}%, dist/bot={meta["mean_distance_per_robot_m"]:.2f}m'
        )
        # Signal clean shutdown
        rclpy.shutdown()

    def _tick(self) -> None:
        if self.done:
            return
        sim_t = self._sim_now()

        if self.phase == 'WAIT_SENSORS':
            if all(r.odom_ready and r.light_ready for r in self.robots):
                self.start_sim_time = sim_t
                self.get_logger().info(
                    f'All {self.N} TurtleBots online (odom + LightIntensityPlugin). Starting iterations!'
                )
                self.phase = 'COMPUTE'
            return

        if self.phase == 'COMPUTE':
            X = self._positions()
            fx = self._lights()
            res = self.engine.compute_targets(X, fx)
            self.last_res = res
            self.targets = res['targets']
            self.step_lengths = np.linalg.norm(self.targets - X, axis=1)
            self._log_iteration(sim_t, res, X, fx)
            self._publish_viz(sim_t, force=True)

            if self.iteration % 10 == 0 or self.iteration <= 3:
                pdist_min = float(np.min(np.linalg.norm(
                    self.peaks[:, None, :] - X[None, :, :], axis=2
                )))
                self.get_logger().info(
                    f'it={self.iteration:3d} t={sim_t:6.1f}s | '
                    f'max_f={float(np.max(fx)):.4f} min_d={pdist_min:.4f}m | '
                    f'msgs={res["msgs_total"]:2d} | '
                    f'roles={[MODE_NAMES[int(m)][0].upper() for m in res["mode"]]}'
                )

            if np.all(res['mode'] == LANDED):
                self.all_landed_streak += 1
            else:
                self.all_landed_streak = 0

            if (self.iteration >= self.max_iters or
                    (self.early_stop_after > 0 and self.all_landed_streak >= self.early_stop_after)):
                self._finish_run()
                return

            self.iteration += 1
            self.move_start_time = sim_t
            self.phase = 'MOVE'
            return

        if self.phase == 'MOVE':
            self._publish_viz(sim_t)
            finished = self._drive_toward_targets(sim_t)
            if finished:
                self._stop_all()
                self.settle_start_time = sim_t
                self.phase = 'SETTLE'
            return

        if self.phase == 'SETTLE':
            self._stop_all()
            if (sim_t - self.settle_start_time) >= self.settle_sec:
                self.phase = 'COMPUTE'
            return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TPBMOController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if not node.done:
            node._stop_all()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
