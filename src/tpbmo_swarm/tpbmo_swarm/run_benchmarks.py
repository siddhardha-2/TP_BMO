#!/usr/bin/env python3
"""Run TP-BMO ONLY on all test functions from the BMO paper (Jada et al., 2016)
plus the 1-source 6x6 arena test (matching run_single_source.py).

No normal BMO baseline is run here; full TP-BMO convergence curves, accuracy,
jitter, communication, distance, declared sources, and landed fractions are saved.
"""

from __future__ import annotations

import json
import sys
from itertools import product
from pathlib import Path
from typing import Dict, List

import numpy as np
from scipy.optimize import minimize, minimize_scalar

from tpbmo_swarm.tpbmo_math import Benchmark, evaluate, tp_bmo_sim


# ----------------------------------------------------------- Benchmark funcs
def f1_peaks(X):
    x, y = X[:, 0], X[:, 1]
    return (3 * (1 - x) ** 2 * np.exp(-x ** 2 - (y + 1) ** 2)
            - 10 * (x / 5 - x ** 3 - y ** 5) * np.exp(-x ** 2 - y ** 2)
            - np.exp(-(x + 1) ** 2 - y ** 2) / 3)


def _schwefel_1d(x):
    return -x * np.sin(np.sqrt(np.abs(x)))


def f2_schwefel(X):
    return _schwefel_1d(X).sum(axis=1)


def _rastrigin_1d(x):
    return x ** 2 - 10 * np.cos(2 * np.pi * x)


def f3_rastrigin(X):
    return 20 + _rastrigin_1d(X).sum(axis=1)


def f4_equal(X):
    return (np.cos(X) ** 2).sum(axis=1)


def _maxima_1d(g, lo, hi, n=200001, tol=1e-6):
    xs = np.linspace(lo, hi, n)
    gs = g(xs)
    out = []
    idx = np.where((gs[1:-1] > gs[:-2]) & (gs[1:-1] >= gs[2:]))[0] + 1
    h = xs[1] - xs[0]
    for i in idx:
        r = minimize_scalar(lambda t: -g(np.array([t]))[0],
                            bounds=(xs[i] - h, xs[i] + h), method='bounded',
                            options={'xatol': 1e-10})
        out.append(r.x)
    for end in (lo, hi):
        e = 1e-6
        deriv = (g(np.array([end + e]))[0] - g(np.array([end - e]))[0]) / (2 * e)
        if abs(deriv) < tol:
            out.append(end)
    return np.unique(np.round(out, 8))


def _separable_peaks(g, lo, hi, dim):
    p1 = _maxima_1d(g, lo, hi)
    return np.array(list(product(p1, repeat=dim)), dtype=float)


def _f1_peak_list():
    seeds = [(0.0, 1.6), (-0.45, -0.6), (1.3, 0.0)]
    pk = []
    for s in seeds:
        r = minimize(lambda z: -f1_peaks(z[None, :])[0], np.array(s),
                     method='Nelder-Mead', options={'xatol': 1e-10, 'fatol': 1e-12})
        pk.append(r.x)
    return np.array(pk)


def get_bench(name: str, dim: int = 2) -> Benchmark:
    if name == 'f1':
        return Benchmark('f1 3-peaks', f1_peaks, np.array([-3.0, -3.0]), np.array([3.0, 3.0]),
                         _f1_peak_list(), eps=0.10,
                         bmo=dict(N=50, iters=350, step=0.02, b1=0.0, b2=3.0))
    if name == 'f2':
        lo, hi = -150.0, 150.0
        return Benchmark('f2 Schwefel', f2_schwefel, np.full(2, lo), np.full(2, hi),
                         _separable_peaks(_schwefel_1d, lo, hi, 2), eps=3.0,
                         bmo=dict(N=500, iters=400, step=0.5, b1=0.0, b2=3.0))
    if name == 'f3':
        lo, hi = -5.0, 5.0
        return Benchmark('f3 Rastrigin', f3_rastrigin, np.full(2, lo), np.full(2, hi),
                         _separable_peaks(_rastrigin_1d, lo, hi, 2), eps=0.10,
                         bmo=dict(N=1000, iters=120, step=0.009, b1=0.1, b2=3.0))
    if name == 'f4':
        lo, hi = -np.pi, np.pi
        n_paper = {2: 41, 3: 150, 4: 500}
        return Benchmark(f'f4 equal-peaks m={dim}', f4_equal, np.full(dim, lo), np.full(dim, hi),
                         _separable_peaks(lambda x: np.cos(x) ** 2, lo, hi, dim), eps=0.20,
                         bmo=dict(N=n_paper[dim], iters=150, step=0.1, b1=0.0, b2=0.3))
    raise ValueError(name)


def _mean_or_none(rows: List[Dict], k: str):
    vals = np.array([r.get(k, np.nan) for r in rows], float)
    return float(np.nanmean(vals)) if np.isfinite(vals).any() else None


def _std_or_none(rows: List[Dict], k: str):
    vals = np.array([r.get(k, np.nan) for r in rows], float)
    return float(np.nanstd(vals)) if np.isfinite(vals).any() else None


def _run_tpbmo_bench(key: str, name: str, dim: int, runs: int) -> Dict:
    b = get_bench(name, dim)
    p = b.bmo
    N, T = p['N'], p['iters']
    rows = []
    pr_curves = []
    for seed in range(runs):
        rt = tp_bmo_sim(b, N, T, np.random.default_rng(1000 + seed),
                        p['step'], p['b1'], p['b2'],
                        r0_frac=0.04, rmax_frac=0.08)
        m = evaluate(rt, b, N)
        pr_curves.append(m['pr_t'])
        rows.append(m)

    pr_mat = np.stack(pr_curves, axis=0)  # (runs, T)
    return {
        'label': b.name,
        'peaks': int(len(b.peaks)),
        'dim': int(dim),
        'N': int(N),
        'step': float(p['step']),
        'b1': float(p['b1']),
        'b2': float(p['b2']),
        'iters': int(T),
        'eps': float(b.eps),
        'runs': int(runs),
        'peaks_found_pct': round(100.0 * float(np.mean([r['PR'] for r in rows])), 2),
        'peaks_found_std': round(100.0 * float(np.std([r['PR'] for r in rows])), 2),
        'T50': _mean_or_none(rows, 'T50'),
        'T90': _mean_or_none(rows, 'T90'),
        'T100': _mean_or_none(rows, 'T100'),
        'pct_runs_all_peaks': round(100.0 * float(np.mean([np.isfinite(r['T100']) for r in rows])), 1),
        'pct_runs_90pct': round(100.0 * float(np.mean([np.isfinite(r['T90']) for r in rows])), 1),
        'err_mean': _mean_or_none(rows, 'err'),
        'err_std': _std_or_none(rows, 'err'),
        'jitter_mean': _mean_or_none(rows, 'jitter'),
        'msgs_per_bot_it': round(float(np.mean([r['msgs'] / N / T for r in rows])), 4),
        'dist_arena_widths': _mean_or_none(rows, 'dist'),
        'landed_frac': _mean_or_none(rows, 'landed_frac'),
        'true_src_mean': _mean_or_none(rows, 'true_src'),
        'dup_src_mean': _mean_or_none(rows, 'dup_src'),
        'false_src_mean': _mean_or_none(rows, 'false_src'),
        'src_err_mean': _mean_or_none(rows, 'src_err'),
        'n_candidates_mean': _mean_or_none(rows, 'n_candidates'),
        'pr_curve_mean': [round(float(x), 5) for x in pr_mat.mean(axis=0)],
        'pr_curve_min': [round(float(x), 5) for x in pr_mat.min(axis=0)],
        'pr_curve_max': [round(float(x), 5) for x in pr_mat.max(axis=0)],
    }


def _run_single_source_suite(seeds: int = 30) -> Dict:
    arena, a, step, T, eps = 3.0, 0.5, 0.05, 600, 0.10
    ns = [3, 5, 6, 10, 20]
    out = {}
    for N in ns:
        rows = []
        pr_curves = []
        for s in range(seeds):
            peak = np.random.default_rng(s).uniform(-2, 2, 2)

            def lf(X, pk=peak):
                return 1.0 / (1.0 + ((X - pk) ** 2).sum(1) / a ** 2)

            b = Benchmark('1 source', lf, np.full(2, -arena), np.full(2, arena), peak[None, :], eps=eps)
            rt = tp_bmo_sim(b, N, T, np.random.default_rng(s + 1), step, 0.0, 1.0,
                            r0_frac=0.25, rmax_frac=1.0)
            m = evaluate(rt, b, N)
            pr_curves.append(m['pr_t'])
            rows.append(m)

        pr_mat = np.stack(pr_curves, axis=0)
        out[f'N={N}'] = {
            'N': int(N),
            'iters': int(T),
            'runs': int(seeds),
            'found_pct': round(100.0 * float(np.mean([r['PR'] for r in rows])), 1),
            'T_all_median': float(np.nanmedian([r['T100'] for r in rows])),
            'T_all_mean': _mean_or_none(rows, 'T100'),
            'err_median': float(np.nanmedian([r['err'] for r in rows])),
            'jitter_median': float(np.nanmedian([r['jitter'] for r in rows])),
            'msgs_per_bot_it': round(float(np.mean([r['msgs'] / N / T for r in rows])), 4),
            'dist_arena_widths': float(np.mean([r['dist'] for r in rows])),
            'landed_frac': float(np.mean([r['landed_frac'] for r in rows])),
            'true_src_mean': float(np.mean([r['true_src'] for r in rows])),
            'false_src_mean': float(np.mean([r['false_src'] for r in rows])),
            'pr_curve_mean': [round(float(x), 5) for x in pr_mat.mean(axis=0)],
        }
    return out


def main():
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path('/home/siddhardha/Music/TP_BMO_WS/results/tpbmo_tests.json')
    out_path.parent.mkdir(parents=True, exist_ok=True)

    jobs = [
        ('f1', 'f1', 2, 20),
        ('f2', 'f2', 2, 5),
        ('f3', 'f3', 2, 3),
        ('f4_m2', 'f4', 2, 10),
        ('f4_m3', 'f4', 3, 5),
        ('f4_m4', 'f4', 4, 3),
    ]
    results = {}
    print('Running TP-BMO ONLY on all BMO paper test functions...')
    for key, name, dim, runs in jobs:
        val = _run_tpbmo_bench(key, name, dim, runs)
        results[key] = val
        print(f"  {key:6s} ({val['peaks']:3d} peaks, N={val['N']:4d}) | "
              f"found={val['peaks_found_pct']:5.1f}% | "
              f"T50={val['T50']:.1f} T90={val['T90']:.1f} | "
              f"err={val['err_mean']:.5f} | jitter={val['jitter_mean']:.5f} | "
              f"msgs/bot/it={val['msgs_per_bot_it']:.2f} | landed={val['landed_frac']*100:.0f}%")

    print('Running TP-BMO ONLY on 1-source 6x6 arena (N=3,5,6,10,20, 30 seeds each)...')
    single = _run_single_source_suite(seeds=30)
    for k, v in single.items():
        print(f"  {k:4s} | found={v['found_pct']:5.1f}% | T_all={v['T_all_median']:5.1f} | "
              f"err={v['err_median']:.5f} | jitter={v['jitter_median']:.5f} | "
              f"msgs/bot/it={v['msgs_per_bot_it']:.2f} | landed={v['landed_frac']*100:.0f}%")

    payload = {'multi_source': results, 'single_source_6x6': single}
    out_path.write_text(json.dumps(payload, indent=2), encoding='utf-8')
    print(f'Saved TP-BMO-only test results to {out_path}')


if __name__ == '__main__':
    main()
