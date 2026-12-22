"""Exact mathematical implementation of TP-BMO
(Territorial Perching Butterfly Mating Optimization).

Two interfaces are provided:
  1. Stateful step-by-step engine (`TPBMOEngine`) used by the live ROS 2
     Gazebo Harmonic controller, consuming actual robot world poses and live
     LightIntensityPlugin readings each iteration.
  2. Vectorised simulation helper (`tp_bmo_sim` + `evaluate`) used to run
     and evaluate TP-BMO across multimodal test functions and 6x6 arenas.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List

import numpy as np
from scipy.spatial import cKDTree

SEARCH, FOLLOW, PERCH, SOURCE, LEAVE, LANDED = range(6)
MODE_NAMES = ["search", "follow", "perch", "source", "leave", "landed"]


def pairwise_dist(A: np.ndarray, B: np.ndarray) -> np.ndarray:
    """Euclidean distance matrix between rows of A (n, d) and B (m, d)."""
    sq = (A * A).sum(1)[:, None] + (B * B).sum(1)[None, :] - 2.0 * (A @ B.T)
    return np.sqrt(np.maximum(sq, 0.0))


def _units(rng: np.random.Generator, n: int, d: int) -> np.ndarray:
    u = rng.standard_normal((n, d))
    nrm = np.linalg.norm(u, axis=1, keepdims=True)
    nrm = np.where(nrm < 1e-12, 1.0, nrm)
    return u / nrm


# ============================================================ Live ROS2 Engine
class TPBMOEngine:
    """Stateful TP-BMO engine driven by live Gazebo poses and light readings.

    Implements all 6 phases of TP-BMO:
      1. UV update:          UV_i(t) = max(0, b1 * UV_i(t-1) + b2 * f(x_i(t)))
      2. Claimed sources:    shadow within 2*R_c (UV=0), turn-away within R_c
                             (switch to LEAVE; retire as LANDED after k_ret)
      3. Local UV sharing:   inside each robot's own territory T_j (radius r_j),
                             UV_{j->i} = UV_j * d_ji^-1 / sum_{k in T_j} d_jk^-1
      4. Role selection &    SEARCH (heard nobody), PERCH (nobody brighter),
         adaptive radius:    FOLLOW (argmax brighter UV_{j->i});
                             r_i grows if n_i < theta, shrinks if n_i > theta
      5. Source confirm:     PERCH with >=1 follower (or flat lone SEARCH) for
                             K consecutive iterations -> SOURCE (UV-dark, claims
                             R_c, releases followers to LEAVE)
      6. Movement:           FOLLOW one step short of mate, SEARCH run-and-tumble,
                             LEAVE away from source, SOURCE compass probe out/back
                             (land when sigma < sig_min), PERCH/LANDED halt,
                             plus duplicate source resolution within R_c.
    """

    def __init__(
        self,
        n_robots: int,
        lo: np.ndarray,
        hi: np.ndarray,
        arena_width: float = 6.0,
        step: float = 0.22,
        b1: float = 0.0,
        b2: float = 1.0,
        r0_frac: float = 0.25,
        rmax_frac: float = 1.0,
        theta: int = 2,
        c_r: float = 0.3,
        K: int = 5,
        grow: float = 2.0,
        shrink: float = 0.5,
        sig_min_frac: float = 0.02,
        retire_after: int = 3,
        tumble: float = 0.3,
        seed: int = 42,
    ):
        self.N = n_robots
        self.d = len(lo)
        self.lo = np.asarray(lo, dtype=float)
        self.hi = np.asarray(hi, dtype=float)
        self.W = float(arena_width)
        self.step = float(step)
        self.b1 = float(b1)
        self.b2 = float(b2)
        self.r0 = r0_frac * self.W
        self.rmax = rmax_frac * self.W
        self.rmin = 0.25 * self.r0
        self.Rc = self.r0
        self.theta = theta
        self.c_r = float(c_r)
        self.K = int(K)
        self.grow = float(grow)
        self.shrink = float(shrink)
        self.sig_min = sig_min_frac * self.step
        self.retire_after = int(retire_after)
        self.tumble = float(tumble)
        self.rng = np.random.default_rng(seed)

        self.mode = np.full(self.N, SEARCH, dtype=int)
        self.r = np.full(self.N, self.r0, dtype=float)
        self.UV = np.zeros(self.N, dtype=float)
        self.fprev = np.full(self.N, -np.inf, dtype=float)
        self.h = _units(self.rng, self.N, self.d)
        self.stable = np.zeros(self.N, dtype=int)
        self.flat = np.zeros(self.N, dtype=int)
        self.turned = np.zeros(self.N, dtype=int)
        self.is_src = np.zeros(self.N, dtype=bool)
        self.P = np.zeros((self.N, self.d), dtype=float)
        self.fP = np.zeros(self.N, dtype=float)
        self.sig = np.zeros(self.N, dtype=float)
        self.DIRS = np.vstack([np.eye(self.d), -np.eye(self.d)])[
            np.r_[0:2 * self.d].reshape(2, self.d).T.ravel()
        ]  # +e0, -e0, +e1, -e1
        self.kdir = np.zeros(self.N, dtype=int)
        self.tried = np.zeros(self.N, dtype=int)
        self.out = np.zeros(self.N, dtype=bool)
        self.lc = np.zeros((self.N, self.d), dtype=float)
        self.lrho = np.zeros(self.N, dtype=float)
        self.initialized = False
        self.mate = np.full(self.N, -1, dtype=int)
        self.msgs_received = np.zeros(self.N, dtype=int)

    def _start_leave(self, X: np.ndarray, i: int, centre: np.ndarray, rho: float) -> None:
        v = X[i] - centre
        n = np.linalg.norm(v)
        self.h[i] = v / n if n > 1e-12 else _units(self.rng, 1, self.d)[0]
        self.lc[i] = centre
        self.lrho[i] = rho
        self.mode[i] = LEAVE
        self.stable[i] = 0
        self.flat[i] = 0

    def compute_targets(self, X: np.ndarray, fx: np.ndarray) -> Dict:
        X = np.asarray(X, dtype=float).copy()
        fx_in = np.asarray(fx, dtype=float).copy()
        if not self.initialized:
            self.P = X.copy()
            self.initialized = True

        Xn = X.copy()
        act = self.mode != LANDED
        fx_arr = np.full(self.N, np.nan, dtype=float)
        fx_arr[act] = fx_in[act]

        # Phase 1: UV update for active non-source robots
        upd = act & ~self.is_src
        self.UV[upd] = np.maximum(0.0, self.b1 * self.UV[upd] + self.b2 * fx_arr[upd])
        msgs_recv = np.zeros(self.N, dtype=int)
        msgs = 0

        # Phase 2: Claimed sources shadow (2*Rc) and turn-away (Rc)
        src = np.where(self.is_src)[0]
        if len(src):
            Ds = pairwise_dist(X, self.P[src])
            others = act & ~self.is_src
            near = (Ds < 2.0 * self.Rc) & others[:, None]
            msgs += int(near.sum())
            msgs_recv += near.sum(axis=1)
            self.UV[near.any(axis=1)] = 0.0
            inside = (Ds < self.Rc).any(axis=1) & others & (self.mode != LEAVE)
            for i in np.where(inside)[0]:
                self.turned[i] += 1
                if self.turned[i] >= self.retire_after:
                    self.mode[i] = LANDED
                else:
                    self._start_leave(X, i, self.P[src[int(np.argmin(Ds[i]))]], 2.0 * self.Rc)

        # Phases 3 & 4: Local UV sharing inside territory + role selection
        idx = np.where(np.isin(self.mode, (SEARCH, FOLLOW, PERCH)))[0]
        mate = np.full(self.N, -1, dtype=int)
        if len(idx):
            D = pairwise_dist(X[idx], X[idx])
            np.fill_diagonal(D, np.inf)
            S = D < self.r[idx][:, None]  # S[j, i]: i is inside j's territory circle
            msgs += int(S.sum())
            msgs_recv[idx] += S.sum(axis=0)

            Wt = np.where(S, 1.0 / np.maximum(D, 1e-12), 0.0)
            ws = Wt.sum(axis=1, keepdims=True)
            ws[ws == 0.0] = 1.0
            R = self.UV[idx][:, None] * Wt / ws  # R[j, i] = UV_{j->i}

            heard = S.any(axis=0)
            better = S & (self.UV[idx][:, None] > self.UV[idx][None, :])
            score = np.where(better, R, -np.inf)
            m = score.argmax(axis=0)
            has = np.isfinite(score.max(axis=0))
            uvpos = self.UV[idx] > 0.0

            new_mode = np.where(has, FOLLOW, np.where(heard & uvpos, PERCH, SEARCH))
            self.mode[idx] = new_mode
            mate[idx[has]] = idx[m[has]]

            # Adaptive territory radius
            n_own = S.sum(axis=1)
            self.r[idx] = np.clip(
                np.where(
                    n_own < self.theta,
                    self.r[idx] * (1.0 + self.c_r),
                    np.where(n_own > self.theta, self.r[idx] * (1.0 - self.c_r), self.r[idx]),
                ),
                self.rmin,
                self.rmax,
            )

            fol = np.bincount(m[has], minlength=len(idx))
            perch_ok = (new_mode == PERCH) & (fol > 0)
            self.stable[idx] = np.where(perch_ok, self.stable[idx] + 1, 0)
            climbing = fx_arr[idx] > self.fprev[idx]
            self.flat[idx] = np.where(
                (new_mode == SEARCH) & ~heard & ~climbing & uvpos,
                self.flat[idx] + 1,
                0,
            )

            # Phase 5: Confirm sources
            for i in idx[(self.stable[idx] >= self.K) | (self.flat[idx] >= self.K)]:
                self.is_src[i] = True
                self.mode[i] = SOURCE
                self.P[i] = X[i].copy()
                self.fP[i] = fx_arr[i]
                self.sig[i] = self.step
                self.kdir[i] = 0
                self.tried[i] = 0
                self.out[i] = False
                for a in np.where(mate == i)[0]:
                    self._start_leave(X, int(a), self.P[i], 2.0 * self.Rc)
                    mate[a] = -1

        # Phase 6: Movement (at most one step B_s per robot)
        fm = (self.mode == FOLLOW) & (mate >= 0)
        for i in np.where(fm)[0]:
            v = X[mate[i]] - X[i]
            n = np.linalg.norm(v)
            if n > self.step:
                Xn[i] = X[i] + min(self.step, n - self.step) * v / n

        sr = np.where(self.mode == SEARCH)[0]
        if len(sr):
            up = fx_arr[sr] > self.fprev[sr]
            hh = self.h[sr] + self.tumble * self.rng.standard_normal((len(sr), self.d))
            hn = np.linalg.norm(hh, axis=1, keepdims=True)
            hh = hh / np.where(hn < 1e-12, 1.0, hn)
            self.h[sr] = np.where(up[:, None], hh, _units(self.rng, len(sr), self.d))
            Xn[sr] = X[sr] + self.step * self.h[sr]

        for i in np.where(self.mode == LEAVE)[0]:
            if np.linalg.norm(X[i] - self.lc[i]) > self.lrho[i]:
                self.mode[i] = SEARCH
            else:
                Xn[i] = X[i] + self.step * self.h[i]

        for i in np.where(self.mode == SOURCE)[0]:
            if self.out[i]:
                self.out[i] = False
                if fx_arr[i] > self.fP[i] + 5e-4:
                    self.P[i] = X[i].copy()
                    self.fP[i] = fx_arr[i]
                    self.sig[i] = min(self.sig[i] * self.grow, self.step)
                    self.tried[i] = 0
                else:
                    self.kdir[i] = (self.kdir[i] + 1) % (2 * self.d)
                    self.tried[i] += 1
                    if self.tried[i] >= 2 * self.d:
                        self.sig[i] *= self.shrink
                        self.tried[i] = 0
                    if self.sig[i] >= self.sig_min and np.linalg.norm(X[i] - self.P[i]) > 1e-12:
                        Xn[i] = self.P[i].copy()
                        continue
            if self.sig[i] < self.sig_min:
                self.mode[i] = LANDED
                Xn[i] = self.P[i].copy()
                continue
            Xn[i] = np.clip(self.P[i] + self.sig[i] * self.DIRS[self.kdir[i]], self.lo, self.hi)
            self.out[i] = True

        # Duplicate source check
        src = np.where(self.is_src)[0]
        if len(src) > 1:
            Dss = pairwise_dist(self.P[src], self.P[src])
            a_, b_ = np.where(np.triu(Dss < self.Rc, 1))
            for a, b in zip(a_, b_):
                i, j = int(src[a]), int(src[b])
                if not (self.is_src[i] and self.is_src[j]):
                    continue
                lose, win = (j, i) if self.fP[i] >= self.fP[j] else (i, j)
                self.is_src[lose] = False
                X[lose] = Xn[lose] = self.P[lose].copy()
                self._start_leave(X, lose, self.P[win], 2.0 * self.Rc)
                self.UV[lose] = 0.0

        # Wall bounce & clip
        hit = (Xn < self.lo) | (Xn > self.hi)
        self.h[hit] *= -1.0
        Xn = np.clip(Xn, self.lo, self.hi)

        self.fprev[act] = fx_arr[act]
        self.mate = mate.copy()
        self.msgs_received = msgs_recv.copy()

        return dict(
            targets=Xn,
            uv=self.UV.copy(),
            mode=self.mode.copy(),
            mate=mate.copy(),
            r=self.r.copy(),
            stable=self.stable.copy(),
            flat=self.flat.copy(),
            turned=self.turned.copy(),
            is_src=self.is_src.copy(),
            sig=self.sig.copy(),
            msgs_total=int(msgs),
            msgs_received=msgs_recv.copy(),
            perch_points=self.P.copy(),
        )

    def all_landed(self) -> bool:
        return bool(np.all(self.mode == LANDED))

    def landed_sources(self) -> np.ndarray:
        mask = self.is_src & (self.mode == LANDED)
        return self.P[mask].copy()

    def active_candidates(self) -> np.ndarray:
        mask = self.is_src & (self.mode != LANDED)
        return self.P[mask].copy()


# ===================================================== Fast TP-BMO Simulation
@dataclass
class Benchmark:
    name: str
    f: Callable[[np.ndarray], np.ndarray]
    lo: np.ndarray
    hi: np.ndarray
    peaks: np.ndarray
    eps: float
    params: dict = field(default_factory=dict)

    @property
    def dim(self) -> int:
        return len(self.lo)

    @property
    def width(self) -> float:
        return float(np.max(self.hi - self.lo))


class Tracker:
    def __init__(self, bench: Benchmark, T: int, window: float = 0.2):
        self.b, self.T = bench, T
        self.pr: List[float] = []
        self.msgs = 0
        self.inter = 0
        self.sense = 0
        self.dist = 0.0
        self.win_from = int(T * (1.0 - window))
        self.win: List[np.ndarray] = []

    def step(self, t: int, Xn: np.ndarray, Xo: np.ndarray, msgs: int, inter: int, nsense: int):
        self.msgs += int(msgs)
        self.inter += int(inter)
        self.sense += int(nsense)
        self.dist += float(np.linalg.norm(Xn - Xo, axis=1).sum())
        d, _ = cKDTree(Xn).query(self.b.peaks)
        self.pr.append(float((d <= self.b.eps).mean()))
        if t >= self.win_from:
            self.win.append(Xn.copy())


def tp_bmo_sim(bench: Benchmark, N: int, T: int, rng: np.random.Generator,
               step: float, b1: float, b2: float, **kwargs) -> Dict:
    tr = Tracker(bench, T)
    X = bench.lo + (bench.hi - bench.lo) * rng.random((N, bench.dim))
    eng = TPBMOEngine(
        N, bench.lo, bench.hi, arena_width=bench.width,
        step=step, b1=b1, b2=b2,
        seed=int(rng.integers(0, 2**31 - 1)), **kwargs
    )
    t0 = time.perf_counter()
    for t in range(T):
        act = eng.mode != LANDED
        fx = np.zeros(N, dtype=float)
        if act.any():
            fx[act] = bench.f(X[act])
        res = eng.compute_targets(X, fx)
        Xn = res["targets"]
        tr.step(t, Xn, X, res["msgs_total"], res["msgs_total"], int(act.sum()))
        X = Xn
    return dict(
        X=X, tr=tr, secs=time.perf_counter() - t0,
        sources=eng.landed_sources(),
        candidates=eng.active_candidates(),
        final_modes=eng.mode.copy(),
    )


def evaluate(res: Dict, bench: Benchmark, N: int) -> Dict:
    tr, X = res["tr"], res["X"]
    peaks, eps = bench.peaks, bench.eps
    P_ = len(peaks)
    pr = np.array(tr.pr)
    d, _ = cKDTree(X).query(peaks)
    found = d <= eps

    def first(th: float) -> float:
        k = np.where(pr >= th - 1e-12)[0]
        return float(k[0] + 1) if len(k) else np.nan

    J = np.stack([Xw[cKDTree(Xw).query(peaks)[1]] for Xw in tr.win])
    jit = np.sqrt(((J - J.mean(0)) ** 2).sum(-1).mean(0))
    S = res["sources"]
    out = dict(
        PR=float(found.mean()),
        T50=first(0.5),
        T90=first(0.9),
        T100=first(1.0),
        err=float(d[found].mean()) if found.any() else np.nan,
        jitter=float(jit[found].mean()) if found.any() else np.nan,
        msgs=tr.msgs,
        inter=tr.inter,
        sense=tr.sense,
        secs=res["secs"],
        dist=tr.dist / N / bench.width,
        pr_t=pr,
        n_declared=len(S),
        n_candidates=len(res["candidates"]),
        landed_frac=float((res["final_modes"] == LANDED).mean()),
    )
    if len(S):
        dd, ii = cKDTree(peaks).query(S)
        hit = dd <= eps
        uniq = len(set(ii[hit]))
        out.update(
            true_src=uniq,
            dup_src=int(hit.sum() - uniq),
            false_src=int((~hit).sum()),
            src_err=float(dd[hit].mean()) if hit.any() else np.nan,
            src_recall=uniq / P_,
        )
    else:
        out.update(true_src=0, dup_src=0, false_src=0, src_err=np.nan, src_recall=0.0)
    return out
