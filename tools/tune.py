#!/usr/bin/env python3
"""
Offline Pareto & CMA-ES tuner for CBFExtrapolate
(HybridQuinticSpring2D in src/smoothing.hpp).

Matches the exact C++ runtime observer math:
- Parabolic acceleration feedforward (240 Hz lookahead)
- 2D Mahalanobis innovation gating (evaluated before EWMA variance updates)
- GD nearSolidBoundary vertical velocity projection
- Critically-damped (zeta=1) ZOH state-space observer (wn = 1.67834699 / halfLifeSec)
"""
import argparse
import bisect
import csv
import math
import os
import sys
from dataclasses import dataclass

CHI2_2_99 = 9.21034
KD_CONST = 1.67834699
GATE_DECAY = 0.95
MIN_VAR = 0.25


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


@dataclass
class Params:
    mahal_thresh: float = 9.21034
    teleport_margin_sq: float = 9.0
    hard_reset_floor_sq: float = 2025.0
    min_hl: float = 0.00035
    max_hl_frac: float = 0.22
    bias_div: float = 1.2
    bias_lo: float = 0.35
    bias_hi: float = 2.5


PARAM_FIELDS = [
    "mahal_thresh",
    "teleport_margin_sq",
    "hard_reset_floor_sq",
    "min_hl",
    "max_hl_frac",
    "bias_div",
    "bias_lo",
    "bias_hi",
]

PARAM_BOUNDS = {
    "mahal_thresh": (5.991, 15.0),
    "teleport_margin_sq": (4.0, 25.0),
    "hard_reset_floor_sq": (900.0, 4000.0),
    "min_hl": (0.00015, 0.0008),
    "max_hl_frac": (0.10, 0.38),
    "bias_div": (0.7, 2.2),
    "bias_lo": (0.20, 0.50),
    "bias_hi": (1.5, 3.5),
}


def compute_optimal_half_life(
    error_len: float,
    vel_delta_len: float,
    frame_period_sec: float,
    user_bias_ms: float,
    near_solid_boundary: bool,
    p: Params,
) -> float:
    if near_solid_boundary:
        return p.min_hl

    pos_shock = clamp(error_len / 6.0, 0.0, 1.0)
    vel_shock = clamp(vel_delta_len / 900.0, 0.0, 1.0)
    shock = max(pos_shock, vel_shock)
    smooth_shock = shock * shock * (3.0 - 2.0 * shock)

    max_hl = clamp(frame_period_sec * p.max_hl_frac, 0.0012, 0.0045)
    bias_scale = clamp(user_bias_ms / p.bias_div, p.bias_lo, p.bias_hi)
    auto_hl = (p.min_hl + (max_hl - p.min_hl) * smooth_shock) * bias_scale
    return clamp(auto_hl, p.min_hl, 0.0080)


def _quintic_hermite(p0, v0, a0, p1, v1, a1, t: float, T: float):
    if T <= 1e-9:
        return p1
    t = clamp(t, 0.0, 1.0)
    t2 = t * t
    t3 = t2 * t
    t4 = t3 * t
    t5 = t4 * t
    T2 = T * T

    H0 = 1.0 - 10.0 * t3 + 15.0 * t4 - 6.0 * t5
    H1 = T * (t - 6.0 * t3 + 8.0 * t4 - 3.0 * t5)
    H2 = 0.5 * T2 * (t2 - 3.0 * t3 + 3.0 * t4 - t5)
    H3 = 10.0 * t3 - 15.0 * t4 + 6.0 * t5
    H4 = T * (-4.0 * t3 + 7.0 * t4 - 3.0 * t5)
    H5 = 0.5 * T2 * (t3 - 2.0 * t4 + t5)

    x = H0 * p0[0] + H1 * v0[0] + H2 * a0[0] + H3 * p1[0] + H4 * v1[0] + H5 * a1[0]
    y = H0 * p0[1] + H1 * v0[1] + H2 * a0[1] + H3 * p1[1] + H4 * v1[1] + H5 * a1[1]
    return (x, y)


@dataclass
class Spring:
    offset: tuple = (0.0, 0.0)
    velocity: tuple = (0.0, 0.0)
    prevVel: tuple = (0.0, 0.0)
    lastRenderedPos: tuple = (0.0, 0.0)
    lastRenderTimestamp: float = 0.0
    bridgeStartTime: float = 0.0
    bridgeP0: tuple = (0.0, 0.0)
    bridgeV0: tuple = (0.0, 0.0)
    bridgeA0: tuple = (0.0, 0.0)
    bridging: bool = False
    initialized: bool = False
    ewmaVarX: float = 4.0
    ewmaVarY: float = 4.0
    lastNearSolidBoundary: bool = False

    def step(self, row: dict, p: Params):
        tx, ty = row["targetX"], row["targetY"]
        tvx, tvy = row["targetVelX"], row["targetVelY"]
        lvx, lvy = row["lookVelX"], row["lookVelY"]
        near_boundary = row["nearSolidBoundary"]
        frame_period = row["framePeriod"]
        bias_ms = row["userBiasMs"]
        now = row["tSec"]

        if not self.initialized:
            self.lastRenderedPos = (tx, ty)
            self.prevVel = (tvx, tvy)
            self.lastRenderTimestamp = now
            base_var = max(
                4.0, (tvx * tvx + tvy * tvy) * frame_period * frame_period * 0.25
            )
            self.ewmaVarX = base_var
            self.ewmaVarY = base_var
            self.initialized = True
            return (tx, ty)

        dt = clamp(now - self.lastRenderTimestamp, 0.0, 0.05)
        self.lastRenderTimestamp = now

        target_acc = ((lvx - tvx) * 240.0, (lvy - tvy) * 240.0)
        predicted_pos = (
            self.lastRenderedPos[0] + self.prevVel[0] * dt + target_acc[0] * (0.5 * dt * dt),
            self.lastRenderedPos[1] + self.prevVel[1] * dt + target_acc[1] * (0.5 * dt * dt),
        )

        ex = predicted_pos[0] - tx
        ey = predicted_pos[1] - ty
        err_sq = ex * ex + ey * ey
        mahal_sq = (ex * ex) / self.ewmaVarX + (ey * ey) / self.ewmaVarY
        max_phys_step_sq = max(
            p.hard_reset_floor_sq,
            (tvx * tvx + tvy * tvy) * frame_period * frame_period * p.teleport_margin_sq,
        )
        if (mahal_sq > p.mahal_thresh and err_sq > 16.0) or err_sq > max_phys_step_sq:
            self.offset = (0.0, 0.0)
            self.velocity = (0.0, 0.0)
            self.prevVel = (tvx, tvy)
            self.lastRenderedPos = (tx, ty)
            self.bridging = False
            reset_var = max(
                4.0, (tvx * tvx + tvy * tvy) * frame_period * frame_period * 0.25
            )
            self.ewmaVarX = reset_var
            self.ewmaVarY = reset_var
            return (tx, ty)

        self.ewmaVarX = max(
            MIN_VAR, self.ewmaVarX * GATE_DECAY + ex * ex * (1.0 - GATE_DECAY)
        )
        self.ewmaVarY = max(
            MIN_VAR, self.ewmaVarY * GATE_DECAY + ey * ey * (1.0 - GATE_DECAY)
        )

        if near_boundary and not self.lastNearSolidBoundary:
            self.velocity = (self.velocity[0], 0.0)
        self.lastNearSolidBoundary = near_boundary

        # Overall half-life only sizes the bridge span (as in C++); the
        # critically-damped decay below is per-axis, exactly like C++.
        half_life_sec = compute_optimal_half_life(
            math.sqrt(err_sq),
            math.hypot(tvx - self.prevVel[0], tvy - self.prevVel[1]),
            frame_period,
            bias_ms,
            near_boundary,
            p,
        )
        half_life_x = compute_optimal_half_life(
            abs(ex), abs(tvx - self.prevVel[0]), frame_period, bias_ms,
            near_boundary, p,
        )
        half_life_y = compute_optimal_half_life(
            abs(ey), abs(tvy - self.prevVel[1]), frame_period, bias_ms,
            near_boundary, p,
        )

        if err_sq > 0.0025 and not self.bridging and dt > 1e-7 and not near_boundary:
            self.bridgeStartTime = now - dt
            self.bridgeP0 = self.lastRenderedPos
            self.bridgeV0 = self.prevVel
            inv_dt = 1.0 / dt
            self.bridgeA0 = (
                (tvx - self.prevVel[0]) * inv_dt,
                (tvy - self.prevVel[1]) * inv_dt,
            )
            self.bridging = True

        bridge_span = max(half_life_sec * 1.35, 0.0005)
        if self.bridging and not near_boundary:
            elapsed = now - self.bridgeStartTime
            if elapsed < bridge_span and dt > 1e-7:
                u = elapsed / bridge_span
                bridged = _quintic_hermite(
                    self.bridgeP0,
                    self.bridgeV0,
                    self.bridgeA0,
                    (tx, ty),
                    (tvx, tvy),
                    target_acc,
                    u,
                    bridge_span,
                )
                self.offset = (bridged[0] - tx, bridged[1] - ty)
                self.lastRenderedPos = bridged
                self.prevVel = (tvx, tvy)
                return bridged
            else:
                self.bridging = False
                self.offset = (self.lastRenderedPos[0] - tx, self.lastRenderedPos[1] - ty)
        elif near_boundary:
            self.bridging = False

        off_sq = self.offset[0] ** 2 + self.offset[1] ** 2
        if off_sq > 1e-12 and dt > 0.0:
            # C++ floors each axis at 0.00035 (hard-coded), independent of min_hl
            hl_x = max(half_life_x, 0.00035)
            hl_y = max(half_life_y, 0.00035)
            wx = KD_CONST / hl_x
            wy = KD_CONST / hl_y
            ex_ = math.exp(-wx * dt)
            ey_ = math.exp(-wy * dt)
            tmp_x = (self.velocity[0] + self.offset[0] * wx) * dt
            tmp_y = (self.velocity[1] + self.offset[1] * wy) * dt
            self.velocity = (
                (self.velocity[0] - tmp_x * wx) * ex_,
                (self.velocity[1] - tmp_y * wy) * ey_,
            )
            self.offset = (
                (self.offset[0] + tmp_x) * ex_,
                (self.offset[1] + tmp_y) * ey_,
            )
        else:
            self.offset = (0.0, 0.0)
            self.velocity = (0.0, 0.0)

        smoothed = (tx + self.offset[0], ty + self.offset[1])
        self.lastRenderedPos = smoothed
        self.prevVel = (tvx, tvy)
        return smoothed


def load_rows(path: str, player: int):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if int(r["player"]) != player:
                continue
            rows.append({
                "tSec": float(r["tSec"]),
                "dtSec": float(r["dtSec"]),
                "framePeriod": float(r["framePeriod"]),
                "targetX": float(r["targetX"]),
                "targetY": float(r["targetY"]),
                "targetVelX": float(r["targetVelX"]),
                "targetVelY": float(r["targetVelY"]),
                "lookVelX": float(r["lookVelX"]),
                "lookVelY": float(r["lookVelY"]),
                "nearSolidBoundary": r["nearSolidBoundary"] == "1",
                "userBiasMs": float(r["userBiasMs"]),
            })
    rows.sort(key=lambda r: r["tSec"])
    return rows


def load_truth(path: str, player: int):
    """Real engine positions (telemetry_truth.csv): [(t, x, y)], time-sorted.

    The game runs several update() substeps per frame at almost the same wall
    clock instant; for equal/near-equal times only the last sample is kept,
    because that is the position the renderer's `lastTime` refers to.
    """
    pts = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if int(r["player"]) != player:
                continue
            pts.append((float(r["tSec"]), float(r["x"]), float(r["y"])))
    pts.sort(key=lambda q: q[0])
    out = []
    for q in pts:
        if out and q[0] - out[-1][0] < 1e-5:
            out[-1] = q
        else:
            out.append(q)
    return out


class Truth:
    def __init__(self, pts):
        self.pts = pts
        self.ts = [q[0] for q in pts]

    def at(self, t: float):
        """Linear interpolation between real ticks; None outside the log."""
        i = bisect.bisect_right(self.ts, t)
        if i <= 0 or i >= len(self.pts):
            return None
        a, b = self.pts[i - 1], self.pts[i]
        span = b[0] - a[0]
        if span <= 1e-9:
            return (b[1], b[2])
        u = (t - a[0]) / span
        return (a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u)

    def last_tick_before(self, t: float):
        """Zero-order hold (no extrapolation) baseline."""
        i = bisect.bisect_right(self.ts, t)
        if i <= 0 or i >= len(self.pts):
            return None
        return (self.pts[i - 1][1], self.pts[i - 1][2])


def score_truth(rows, params: Params, truth: Truth, jerk_weight=1.0, lag_weight=1.0,
                mode: str = "filter"):
    """Score against real engine positions.

    mse   = mean squared distance between what is shown and the true position
            at the render time (px^2).
    jerk  = mean squared second difference of the ERROR signal (shown - true),
            i.e. judder the filter adds, with the path's own real acceleration
            removed. (px^2)
    mode: "filter" = the spring filter; "raw" = unsmoothed extrapolated target;
          "hold" = last real tick, no extrapolation.
    """
    spring = Spring()
    errs = []
    for row in rows:
        shown = spring.step(row, params)  # always advance the filter state
        if mode == "raw":
            shown = (row["targetX"], row["targetY"])
        elif mode == "hold":
            shown = truth.last_tick_before(row["tSec"])
        t = truth.at(row["tSec"])
        if t is None or shown is None:
            continue
        errs.append((shown[0] - t[0], shown[1] - t[1]))
    n = len(errs)
    if n < 3:
        return float("inf"), float("inf"), float("inf")
    mse = sum(ex * ex + ey * ey for ex, ey in errs) / n
    jerk = 0.0
    for i in range(2, n):
        jx = errs[i][0] - 2.0 * errs[i - 1][0] + errs[i - 2][0]
        jy = errs[i][1] - 2.0 * errs[i - 1][1] + errs[i - 2][1]
        jerk += jx * jx + jy * jy
    jerk /= n - 2
    return jerk_weight * jerk + lag_weight * mse, jerk, mse


def score(rows, params: Params, jerk_weight: float = 1.0, lag_weight: float = 1.0):
    spring = Spring()
    smoothed_xs, smoothed_ys, target_xs, target_ys = [], [], [], []
    for row in rows:
        sx, sy = spring.step(row, params)
        smoothed_xs.append(sx)
        smoothed_ys.append(sy)
        target_xs.append(row["targetX"])
        target_ys.append(row["targetY"])

    n = len(smoothed_xs)
    if n < 3:
        return float("inf"), float("inf"), float("inf")

    lag_sq_sum = sum(
        (smoothed_xs[i] - target_xs[i]) ** 2 + (smoothed_ys[i] - target_ys[i]) ** 2
        for i in range(n)
    )
    lag = lag_sq_sum / n

    jerk_sum = 0.0
    for i in range(2, n):
        jx = smoothed_xs[i] - 2.0 * smoothed_xs[i - 1] + smoothed_xs[i - 2]
        jy = smoothed_ys[i] - 2.0 * smoothed_ys[i - 1] + smoothed_ys[i - 2]
        jerk_sum += jx * jx + jy * jy
    jerk = jerk_sum / (n - 2)

    combined = jerk_weight * jerk + lag_weight * lag
    return combined, jerk, lag


def split_train_val(rows, val_frac: float = 0.3):
    n = len(rows)
    if n < 10:
        return rows, []
    val_n = max(1, int(n * val_frac))
    return rows[: n - val_n], rows[n - val_n :]


def sample_params(trial) -> Params:
    kwargs = {}
    for field in PARAM_FIELDS:
        lo, hi = PARAM_BOUNDS[field]
        kwargs[field] = trial.suggest_float(field, lo, hi)
    return Params(**kwargs)


def main():
    ap = argparse.ArgumentParser(
        description="Offline CMA-ES & NSGA-II tuner for CBFExtrapolate"
    )
    ap.add_argument("csv_path", help="Path to telemetry CSV")
    ap.add_argument("--player", type=int, default=0, help="0 = player 1, 1 = player 2")
    ap.add_argument("--trials", type=int, default=400, help="Number of Optuna trials")
    ap.add_argument("--jerk-weight", type=float, default=1.0)
    ap.add_argument("--lag-weight", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument(
        "--truth",
        default=None,
        help="telemetry_truth.csv (default: next to csv_path). Strongly "
        "recommended: scores against the real engine position instead of "
        "against the extrapolated target.",
    )
    ap.add_argument(
        "--pareto",
        action="store_true",
        help="Run multi-objective NSGA-II (jerk vs lag)",
    )
    args = ap.parse_args()

    try:
        import optuna
        optuna.logging.set_verbosity(optuna.logging.WARNING)
    except ImportError:
        print(
            "Error: optuna is required. Install with: pip install optuna cmaes",
            file=sys.stderr,
        )
        sys.exit(1)

    rows = load_rows(args.csv_path, args.player)
    if len(rows) < 30:
        print(
            f"Only {len(rows)} rows for player {args.player} -- log a longer session first.",
            file=sys.stderr,
        )
        sys.exit(1)

    train_rows, val_rows = split_train_val(rows, val_frac=0.3)

    truth_path = args.truth or os.path.join(
        os.path.dirname(os.path.abspath(args.csv_path)), "telemetry_truth.csv"
    )
    truth = None
    if os.path.exists(truth_path):
        pts = load_truth(truth_path, args.player)
        if len(pts) >= 30:
            truth = Truth(pts)
    if truth is None:
        print(
            "WARNING: no usable telemetry_truth.csv -- falling back to scoring "
            "against the extrapolated target, which is self-referential and "
            "tends to reward 'no smoothing'. Re-record with the updated mod.\n",
            file=sys.stderr,
        )

    def sc(r, p):
        if truth is None:
            return score(r, p, args.jerk_weight, args.lag_weight)
        return score_truth(r, p, truth, args.jerk_weight, args.lag_weight)

    if truth is not None:
        for name in ("raw", "hold"):
            _, bj, bm = score_truth(val_rows, Params(), truth, args.jerk_weight,
                                    args.lag_weight, mode=name)
            label = ("unsmoothed extrapolated target" if name == "raw"
                     else "no extrapolation (last real tick)")
            print(f"Baseline [val] {label}: mse={bm:.6f} px^2, jerk={bj:.6f}")
    defaults = Params()
    def_train_s, def_train_j, def_train_l = sc(train_rows, defaults)
    def_val_s, def_val_j, def_val_l = sc(val_rows, defaults)

    print(
        f"Loaded {len(rows)} rows (train={len(train_rows)}, val={len(val_rows)}) for player {args.player}."
    )
    print(
        f"Defaults [train] -> combined={def_train_s:.6f} (jerk={def_train_j:.6f}, lag={def_train_l:.6f})"
    )
    print(
        f"Defaults [val]   -> combined={def_val_s:.6f} (jerk={def_val_j:.6f}, lag={def_val_l:.6f})\n"
    )

    if args.pareto:
        print(f"Running NSGA-II Pareto optimization ({args.trials} trials)...")
        sampler = optuna.samplers.NSGAIISampler(seed=args.seed)
        study = optuna.create_study(
            directions=["minimize", "minimize"], sampler=sampler
        )

        def pareto_obj(trial):
            p = sample_params(trial)
            _, j, l = sc(train_rows, p)
            return j, l

        study.optimize(pareto_obj, n_trials=args.trials)

        pareto_trials = sorted(study.best_trials, key=lambda t: t.values[1])
        print(
            f"\nFound {len(pareto_trials)} Pareto-optimal trade-off solutions (sorted low-lag -> low-jerk):"
        )
        for idx, t in enumerate(pareto_trials[:10]):
            p = Params(**t.params)
            _, vj, vl = sc(val_rows, p)
            print(
                f"  [{idx+1}] train(jerk={t.values[0]:.6f}, lag={t.values[1]:.6f}) | "
                f"val(jerk={vj:.6f}, lag={vl:.6f}) | "
                f"min_hl={p.min_hl:.6f}, max_hl_frac={p.max_hl_frac:.4f}, mahal={p.mahal_thresh:.2f}"
            )
    else:
        print(f"Running CMA-ES single-objective optimization ({args.trials} trials)...")
        sampler = optuna.samplers.CmaEsSampler(
            seed=args.seed, warn_independent_sampling=False
        )
        study = optuna.create_study(direction="minimize", sampler=sampler)

        def cma_obj(trial):
            p = sample_params(trial)
            s, _, _ = sc(train_rows, p)
            return s

        study.optimize(cma_obj, n_trials=args.trials)
        best_p = Params(**study.best_params)
        val_s, val_j, val_l = sc(val_rows, best_p)
        imp = 100.0 * (1.0 - val_s / def_val_s) if def_val_s > 0 else 0.0

        print(f"\nValidation improvement over defaults: {imp:.2f}%")
        print(
            f"Optimized [val] -> combined={val_s:.6f} (jerk={val_j:.6f}, lag={val_l:.6f})"
        )
        print("\nBest constants:")
        for field in PARAM_FIELDS:
            print(f"  {field:22s} = {getattr(best_p, field):.6f}")


if __name__ == "__main__":
    main()
