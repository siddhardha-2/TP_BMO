#!/usr/bin/env python3
"""Generate TP-BMO convergence graphs, trajectories, role/territory plots,
step snapshots, movement logs, and multimodal test suite figures.
"""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path
from typing import Dict, List

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np

ROBOT_COLORS = ['#e74c3c', '#2e86c1', '#f39c12', '#27ae60', '#8e44ad', '#17a2b8']
ROLE_COLORS = {
    'search': '#bdc3c7',
    'follow': '#2e86c1',
    'perch': '#f39c12',
    'source': '#1abc9c',
    'leave': '#e67e22',
    'landed': '#2c3e50',
}
ROLE_ORDER = ['search', 'follow', 'perch', 'source', 'leave', 'landed']


def _load_csv(path: Path) -> List[Dict[str, str]]:
    with open(path, 'r', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def _load_json(path: Path) -> Dict:
    with open(path, 'r', encoding='utf-8') as f:
        return json.load(f)


def _light_field_grid(sources: List[Dict], res: int = 240, half_w: float = 3.0):
    xs = np.linspace(-half_w, half_w, res)
    ys = np.linspace(-half_w, half_w, res)
    XX, YY = np.meshgrid(xs, ys)
    Z = np.zeros_like(XX)
    for s in sources:
        d2 = (XX - s['x']) ** 2 + (YY - s['y']) ** 2
        Z += s['intensity'] / (1.0 + d2 / (s['scale_a'] ** 2))
    return XX, YY, Z


def _group_by_robot(mov_rows: List[Dict[str, str]], n_robots: int = 6):
    data = {i: [] for i in range(n_robots)}
    for r in mov_rows:
        data[int(r['robot_id'])].append(r)
    return data


def _setup_style():
    plt.rcParams.update({
        'font.size': 10,
        'axes.titlesize': 12,
        'axes.titleweight': 'bold',
        'axes.labelsize': 10,
        'axes.grid': True,
        'grid.alpha': 0.28,
        'grid.linestyle': '--',
        'figure.facecolor': 'white',
        'axes.facecolor': '#fafbfe',
    })


def plot_arena_trajectories(run_dir: Path, out_file: Path, title_suffix: str = ''):
    meta = _load_json(run_dir / 'run_metadata.json')
    mov = _load_csv(run_dir / 'robot_movements.csv')
    by_bot = _group_by_robot(mov, meta['n_robots'])
    sources = meta['sources']
    half_w = meta['arena_width'] / 2.0

    XX, YY, Z = _light_field_grid(sources, half_w=half_w)
    fig, ax = plt.subplots(figsize=(8.4, 7.8))
    cf = ax.contourf(XX, YY, Z, levels=28, cmap='Purples', alpha=0.88)
    cbar = fig.colorbar(cf, ax=ax, shrink=0.82, pad=0.03)
    cbar.set_label('Light Intensity f(x) [a.u.]')

    decl = meta.get('declared_sources', {}).get('coords', [])
    Rc = meta['params'].get('r0_frac', 0.25) * meta['arena_width']
    for k, (sx, sy) in enumerate(decl):
        ax.add_patch(Circle((sx, sy), Rc, fill=False, edgecolor='#1abc9c',
                            linestyle='-', linewidth=1.6, alpha=0.85,
                            label='Claimed zone R_c' if k == 0 else None))
        ax.add_patch(Circle((sx, sy), 2.0 * Rc, fill=False, edgecolor='#16a085',
                            linestyle=':', linewidth=1.1, alpha=0.55))

    for i in range(meta['n_robots']):
        rows = by_bot[i]
        xs = np.array([float(r['x']) for r in rows])
        ys = np.array([float(r['y']) for r in rows])
        col = ROBOT_COLORS[i % len(ROBOT_COLORS)]
        ax.plot(xs, ys, '-', color=col, linewidth=1.9, alpha=0.86, label=f'tb_{i}')
        ax.scatter(xs[0], ys[0], s=65, color=col, edgecolor='black', linewidth=0.9, zorder=5)
        final_role = rows[-1]['role']
        is_src = int(rows[-1]['is_source'])
        if is_src and final_role == 'landed':
            ax.scatter(xs[-1], ys[-1], s=155, marker='D', color='#1abc9c',
                       edgecolor='black', linewidth=1.3, zorder=8)
        elif final_role == 'landed':
            ax.scatter(xs[-1], ys[-1], s=95, marker='X', color='#2c3e50',
                       edgecolor='white', linewidth=0.8, zorder=7)
        else:
            ax.scatter(xs[-1], ys[-1], s=70, marker='s', color=col,
                       edgecolor='black', linewidth=0.9, zorder=6)
        ax.annotate(f'tb_{i}', (xs[0], ys[0]), xytext=(5, 5), textcoords='offset points',
                    fontsize=8.2, fontweight='bold', color='#111')

    for k, s in enumerate(sources):
        ax.scatter(s['x'], s['y'], s=200, marker='+', color='#000000', linewidth=2.6, zorder=9,
                   label='True light source' if k == 0 else None)
        ax.annotate(f"{s['name']}\n({s['x']:.1f}, {s['y']:.1f})",
                    (s['x'], s['y']), xytext=(8, -22), textcoords='offset points',
                    fontsize=8.5, fontweight='bold', color='#1b1b1b',
                    bbox=dict(boxstyle='round,pad=0.2', fc='white', ec='#888', alpha=0.88))

    ax.set_xlim(-half_w, half_w)
    ax.set_ylim(-half_w, half_w)
    ax.set_aspect('equal')
    ax.set_xlabel('Arena X (m)')
    ax.set_ylabel('Arena Y (m)')
    ax.set_title(f'6×6 m Gazebo Harmonic — TurtleBot Trajectories {title_suffix}\n'
                 f'(● start  |  ◆ landed source  |  × retired  |  ■ active  |  + true peak)')
    ax.legend(loc='upper left', fontsize=8, framealpha=0.92, ncol=2)
    fig.tight_layout()
    fig.savefig(out_file, dpi=180)
    plt.close(fig)


def plot_convergence(run_dir: Path, out_file: Path, title_suffix: str = ''):
    meta = _load_json(run_dir / 'run_metadata.json')
    mov = _load_csv(run_dir / 'robot_movements.csv')
    sum_rows = _load_csv(run_dir / 'iterations_summary.csv')
    by_bot = _group_by_robot(mov, meta['n_robots'])

    fig, axes = plt.subplots(2, 2, figsize=(13.6, 9.2))

    ax = axes[0, 0]
    for i in range(meta['n_robots']):
        rows = by_bot[i]
        it = [int(r['iteration']) for r in rows]
        dist = [float(r['dist_to_nearest_source']) for r in rows]
        ax.plot(it, dist, color=ROBOT_COLORS[i % len(ROBOT_COLORS)], linewidth=1.8, label=f'tb_{i}')
    ax.axhline(meta['eps'], color='#c0392b', linestyle='--', linewidth=1.3, label=f"Capture ε = {meta['eps']:.2f} m")
    ax.set_title('Distance of Each TurtleBot to Nearest Light Source')
    ax.set_xlabel('Iteration t')
    ax.set_ylabel('Distance (m)')
    ax.legend(fontsize=8, ncol=2)

    ax = axes[0, 1]
    it_s = [int(r['iteration']) for r in sum_rows]
    min_d = [max(1e-4, float(r['min_dist_to_peaks'])) for r in sum_rows]
    max_pk = [max(1e-4, float(r['max_peak_err'])) for r in sum_rows]
    ax.semilogy(it_s, min_d, color='#1abc9c', linewidth=2.3, label='Nearest robot to any peak')
    ax.semilogy(it_s, max_pk, color='#8e44ad', linewidth=2.0, linestyle='-.', label='Worst peak error (all sources)')
    ax.axhline(meta['eps'], color='#c0392b', linestyle='--', linewidth=1.3, label=f"Capture ε = {meta['eps']:.2f} m")
    ax.set_title('Peak Localization Error Convergence (Log Scale)')
    ax.set_xlabel('Iteration t')
    ax.set_ylabel('Localization Error (m)')
    ax.legend(fontsize=8.5)

    ax = axes[1, 0]
    for i in range(meta['n_robots']):
        rows = by_bot[i]
        it = [int(r['iteration']) for r in rows]
        li = [float(r['light_intensity']) for r in rows]
        ax.plot(it, li, color=ROBOT_COLORS[i % len(ROBOT_COLORS)], linewidth=1.8, label=f'tb_{i}')
    ax.set_title('Live LightIntensityPlugin Reading f(xᵢ) per TurtleBot')
    ax.set_xlabel('Iteration t')
    ax.set_ylabel('Light Intensity f(xᵢ)')
    ax.legend(fontsize=8, ncol=2)

    ax = axes[1, 1]
    for i in range(meta['n_robots']):
        rows = by_bot[i]
        it = [int(r['iteration']) for r in rows]
        uv = [float(r['uv']) for r in rows]
        ax.plot(it, uv, color=ROBOT_COLORS[i % len(ROBOT_COLORS)], linewidth=1.8, label=f'tb_{i}')
    ax.set_title('UV Brightness Signal UVᵢ(t) (TP-BMO + Shadow Rule)')
    ax.set_xlabel('Iteration t')
    ax.set_ylabel('UV Signal')
    ax.legend(fontsize=8, ncol=2)

    fig.suptitle(f'TP-BMO Convergence Curves in Gazebo Harmonic {title_suffix}',
                 fontsize=14, fontweight='bold')
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(out_file, dpi=180)
    plt.close(fig)


def plot_roles_and_territory(run_dir: Path, out_file: Path, title_suffix: str = ''):
    meta = _load_json(run_dir / 'run_metadata.json')
    mov = _load_csv(run_dir / 'robot_movements.csv')
    sum_rows = _load_csv(run_dir / 'iterations_summary.csv')
    by_bot = _group_by_robot(mov, meta['n_robots'])

    fig, axes = plt.subplots(2, 1, figsize=(12.2, 8.0), sharex=True)
    ax = axes[0]
    it_s = [int(r['iteration']) for r in sum_rows]
    stacks = [[int(r[f'{role}_count']) for r in sum_rows] for role in ROLE_ORDER]
    ax.stackplot(it_s, stacks, labels=[r.upper() for r in ROLE_ORDER],
                 colors=[ROLE_COLORS[r] for r in ROLE_ORDER], alpha=0.88)
    ax.set_ylabel('Number of TurtleBots')
    ax.set_ylim(0, meta['n_robots'])
    ax.set_title(f'TP-BMO Swarm Role Evolution {title_suffix}')
    ax.legend(loc='upper right', ncol=6, fontsize=8.5, framealpha=0.92)

    ax = axes[1]
    for i in range(meta['n_robots']):
        rows = by_bot[i]
        it = [int(r['iteration']) for r in rows]
        rad = [float(r['territory_radius']) for r in rows]
        ax.plot(it, rad, color=ROBOT_COLORS[i % len(ROBOT_COLORS)], linewidth=1.9, label=f'tb_{i}')
    ax.set_xlabel('Iteration t')
    ax.set_ylabel('Territory Radius rᵢ(t) (m)')
    ax.set_title('Adaptive Territory Radius rᵢ(t) (θ = 2, c_r = 0.30)')
    ax.legend(loc='best', ncol=6, fontsize=8.5)

    fig.tight_layout()
    fig.savefig(out_file, dpi=180)
    plt.close(fig)


def plot_step_snapshots(run_dir: Path, out_file: Path, title_suffix: str = ''):
    meta = _load_json(run_dir / 'run_metadata.json')
    mov = _load_csv(run_dir / 'robot_movements.csv')
    sum_rows = _load_csv(run_dir / 'iterations_summary.csv')
    total_it = len(sum_rows) - 1
    if total_it < 3:
        return
    snap_iters = [0, max(1, total_it // 6), max(2, total_it // 3), total_it]
    sources = meta['sources']
    half_w = meta['arena_width'] / 2.0
    XX, YY, Z = _light_field_grid(sources, res=160, half_w=half_w)

    fig, axes = plt.subplots(2, 2, figsize=(10.6, 10.0))
    for ax, sit in zip(axes.flat, snap_iters):
        ax.contourf(XX, YY, Z, levels=20, cmap='Purples', alpha=0.82)
        rows = [r for r in mov if int(r['iteration']) == sit]
        pos_map = {int(r['robot_id']): (float(r['x']), float(r['y'])) for r in rows}
        for r in rows:
            i = int(r['robot_id'])
            x, y = float(r['x']), float(r['y'])
            rad = float(r['territory_radius'])
            role = r['role']
            mate = int(r['mate_id'])
            is_src = int(r['is_source'])
            if role in ('search', 'follow', 'perch'):
                ax.add_patch(Circle((x, y), rad, fill=False, edgecolor='#5b7db1',
                                    linestyle='--', linewidth=0.75, alpha=0.45))
            if role == 'source':
                Rc = meta['params'].get('r0_frac', 0.25) * meta['arena_width']
                ax.add_patch(Circle((x, y), Rc, fill=False, edgecolor='#1abc9c',
                                    linestyle='-', linewidth=1.35, alpha=0.85))
            if mate >= 0 and mate in pos_map:
                mx, my = pos_map[mate]
                ax.annotate('', xy=(mx, my), xytext=(x, y),
                            arrowprops=dict(arrowstyle='->', color='#2980b9', lw=1.2, alpha=0.8))
            mk = 'D' if (is_src and role == 'landed') else ('X' if role == 'landed' else 'o')
            fc = ROLE_COLORS.get(role, '#333')
            ax.scatter(x, y, s=100 if mk == 'D' else 75, marker=mk, color=fc,
                       edgecolor='black', linewidth=0.9, zorder=6)
            ax.annotate(f'{i}', (x, y), ha='center', va='center', fontsize=6.5,
                        color='white' if role in ('follow', 'landed', 'source') else 'black',
                        fontweight='bold', zorder=7)
        for s in sources:
            ax.scatter(s['x'], s['y'], s=140, marker='+', color='black', linewidth=2.2, zorder=8)
        ax.set_xlim(-half_w, half_w)
        ax.set_ylim(-half_w, half_w)
        ax.set_aspect('equal')
        ax.set_title(f'Iteration t = {sit}')
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')

    handles = [plt.Line2D([0], [0], marker='D' if r == 'landed' else 'o', color='w',
                          markerfacecolor=ROLE_COLORS[r], markeredgecolor='black',
                          markersize=8, label=r.upper()) for r in ROLE_ORDER]
    fig.legend(handles=handles, loc='lower center', ncol=6, fontsize=9, framealpha=0.95)
    fig.suptitle(f'TP-BMO Step Progression in Gazebo Harmonic {title_suffix}',
                 fontsize=14, fontweight='bold')
    fig.tight_layout(rect=[0, 0.04, 1, 0.96])
    fig.savefig(out_file, dpi=180)
    plt.close(fig)


def plot_movement_stats(run_dir: Path, out_file: Path, title_suffix: str = ''):
    meta = _load_json(run_dir / 'run_metadata.json')
    mov = _load_csv(run_dir / 'robot_movements.csv')
    sum_rows = _load_csv(run_dir / 'iterations_summary.csv')
    by_bot = _group_by_robot(mov, meta['n_robots'])

    fig, axes = plt.subplots(1, 3, figsize=(15.0, 4.6))

    ax = axes[0]
    for i in range(meta['n_robots']):
        rows = by_bot[i]
        ax.plot([int(r['iteration']) for r in rows],
                [float(r['cumulative_dist']) for r in rows],
                color=ROBOT_COLORS[i % len(ROBOT_COLORS)], linewidth=1.9, label=f'tb_{i}')
    ax.set_title('Cumulative Distance Driven')
    ax.set_xlabel('Iteration t')
    ax.set_ylabel('Distance (m)')
    ax.legend(fontsize=8, ncol=2)

    ax = axes[1]
    it_s = [int(r['iteration']) for r in sum_rows]
    ax.plot(it_s, [float(r['msgs_per_robot']) for r in sum_rows],
            color='#2e86c1', linewidth=2.0, label='Msgs / robot / iter')
    ax.axhline(meta['msgs_per_robot_per_iter'], color='#e67e22', linestyle='--', linewidth=1.4,
               label=f"Mean = {meta['msgs_per_robot_per_iter']:.2f}")
    ax.set_title('Local UV Messages per Robot')
    ax.set_xlabel('Iteration t')
    ax.set_ylabel('Messages / Robot / Iter')
    ax.legend(fontsize=8.5)

    ax = axes[2]
    names = [f'tb_{i}' for i in range(meta['n_robots'])]
    final_d = [float(by_bot[i][-1]['dist_to_nearest_source']) for i in range(meta['n_robots'])]
    msgs_tot = [sum(int(r['msgs_received']) for r in by_bot[i]) for i in range(meta['n_robots'])]
    bars = ax.bar(names, final_d, color=ROBOT_COLORS[:meta['n_robots']], edgecolor='black', linewidth=0.7)
    for bar, d, m in zip(bars, final_d, msgs_tot):
        ax.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.05,
                f'{d:.3f}m\n({m} msg)', ha='center', va='bottom', fontsize=7.5)
    ax.set_title('Final Distance to Peak & Total Msgs')
    ax.set_ylabel('Final Distance to Nearest Peak (m)')
    ax.set_ylim(0, max(final_d) * 1.28)

    fig.suptitle(f'Per-TurtleBot Movement & Communication Telemetry {title_suffix}',
                 fontsize=13.5, fontweight='bold')
    fig.tight_layout(rect=[0, 0, 1, 0.93])
    fig.savefig(out_file, dpi=180)
    plt.close(fig)


def plot_tpbmo_multimodal_tests(tests_json: Path, out_file: Path):
    data = _load_json(tests_json)
    ms = data['multi_source']
    ss = data['single_source_6x6']

    fig, axes = plt.subplots(2, 2, figsize=(14.0, 9.4))

    # (a) Convergence curves: % of peaks found vs iteration (multimodal test functions)
    ax = axes[0, 0]
    palette = ['#e74c3c', '#2e86c1', '#27ae60', '#f39c12', '#8e44ad', '#17a2b8']
    for col, (k, v) in zip(palette, ms.items()):
        y = np.array(v['pr_curve_mean']) * 100.0
        x = np.arange(1, len(y) + 1)
        ax.plot(x, y, color=col, linewidth=2.1,
                label=f"{v['label']} ({v['peaks']} peaks, N={v['N']})")
    ax.set_title('TP-BMO Convergence on Multimodal Test Functions')
    ax.set_xlabel('Iteration t')
    ax.set_ylabel('Peaks Found (%)')
    ax.set_ylim(0, 105)
    ax.legend(fontsize=8, loc='lower right')

    # (b) 1-source 6x6 convergence curves for N = 3, 5, 6, 10, 20
    ax = axes[0, 1]
    spal = ['#c0392b', '#e67e22', '#27ae60', '#2e86c1', '#8e44ad']
    for col, (k, v) in zip(spal, ss.items()):
        y = np.array(v['pr_curve_mean']) * 100.0
        x = np.arange(1, len(y) + 1)
        ax.plot(x, y, color=col, linewidth=2.1,
                label=f"{k} (median T={v['T_all_median']:.0f}, err={v['err_median']:.4f})")
    ax.set_title('TP-BMO Convergence: 1-Source 6×6 m Arena (30 Seeds Each)')
    ax.set_xlabel('Iteration t')
    ax.set_ylabel('Runs Within ε = 0.10 m (%)')
    ax.set_xlim(0, 180)
    ax.set_ylim(0, 105)
    ax.legend(fontsize=8, loc='lower right')

    # (c) Final Position Error (log scale) across multi-source benchmarks
    ax = axes[1, 0]
    labels = [v['label'] for v in ms.values()]
    errs = [v['err_mean'] for v in ms.values()]
    bars = ax.barh(labels, errs, color='#2e86c1', edgecolor='black', linewidth=0.6, alpha=0.9)
    ax.set_xscale('log')
    ax.invert_yaxis()
    ax.set_xlabel('Mean Position Error (domain units, log scale)')
    ax.set_title('TP-BMO Final Peak Position Error')
    for bar, e in zip(bars, errs):
        ax.text(e * 1.15, bar.get_y() + bar.get_height() / 2, f'{e:.5f}',
                va='center', fontsize=8.5, fontweight='bold')
    ax.set_xlim(min(errs) * 0.5, max(errs) * 4.0)

    # (d) Communication (msgs/robot/iter) & Landed %
    ax = axes[1, 1]
    msgs = [v['msgs_per_bot_it'] for v in ms.values()]
    bars = ax.barh(labels, msgs, color='#1abc9c', edgecolor='black', linewidth=0.6, alpha=0.9)
    ax.invert_yaxis()
    ax.set_xlabel('Messages Received per Robot per Iteration')
    ax.set_title('TP-BMO Communication Cost (Local Territory Sharing)')
    for bar, m, v in zip(bars, msgs, ms.values()):
        ax.text(m + 0.05, bar.get_y() + bar.get_height() / 2,
                f"{m:.2f} msg | {v['landed_frac']*100:.0f}% landed",
                va='center', fontsize=8.2, fontweight='bold')
    ax.set_xlim(0, max(msgs) * 1.55)

    fig.suptitle('TP-BMO Results on Multimodal & 1-Source 6×6 m Test Functions',
                 fontsize=14, fontweight='bold')
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(out_file, dpi=180)
    plt.close(fig)


def main():
    _setup_style()
    base = Path(sys.argv[1]) if len(sys.argv) > 1 else Path('/home/siddhardha/Music/TP_BMO_WS/results')
    figs = base / 'figures'
    figs.mkdir(parents=True, exist_ok=True)

    single_tp = base / 'gazebo_single_tpbmo'
    dual_tp = base / 'gazebo_dual_tpbmo'
    tests_json = base / 'tpbmo_tests.json'

    if (single_tp / 'run_metadata.json').exists():
        ms = _load_json(single_tp / 'run_metadata.json')
        ns = ms['n_robots']
        plot_arena_trajectories(single_tp, figs / '01_gazebo_single_trajectories.png',
                                f'(Single Source, {ns} TurtleBots, TP-BMO)')
        plot_convergence(single_tp, figs / '02_gazebo_single_convergence.png',
                         f'(Single Source, {ns} TurtleBots)')
        plot_roles_and_territory(single_tp, figs / '03_gazebo_single_roles_territory.png',
                                 f'(Single Source, {ns} TurtleBots, TP-BMO)')
        plot_step_snapshots(single_tp, figs / '04_gazebo_single_snapshots.png',
                            f'(Single Source, {ns} TurtleBots)')
        plot_movement_stats(single_tp, figs / '05_gazebo_single_movement_stats.png',
                            f'(Single Source, {ns} TurtleBots)')

    if tests_json.exists():
        plot_tpbmo_multimodal_tests(tests_json, figs / '06_tpbmo_multimodal_tests.png')

    if (dual_tp / 'run_metadata.json').exists():
        md = _load_json(dual_tp / 'run_metadata.json')
        nd = md['n_robots']
        plot_arena_trajectories(dual_tp, figs / '07_gazebo_dual_trajectories.png',
                                f'(Dual Source A & B, {nd} TurtleBots, TP-BMO)')
        plot_convergence(dual_tp, figs / '08_gazebo_dual_convergence.png',
                         f'(Dual Source A & B, {nd} TurtleBots)')
        plot_roles_and_territory(dual_tp, figs / '09_gazebo_dual_roles_territory.png',
                                 f'(Dual Source A & B, {nd} TurtleBots, TP-BMO)')
        plot_step_snapshots(dual_tp, figs / '10_gazebo_dual_snapshots.png',
                            f'(Dual Source A & B, {nd} TurtleBots)')
        plot_movement_stats(dual_tp, figs / '11_gazebo_dual_movement_stats.png',
                            f'(Dual Source A & B, {nd} TurtleBots)')

    print(f'All TP-BMO plots saved to {figs}')


if __name__ == '__main__':
    main()
