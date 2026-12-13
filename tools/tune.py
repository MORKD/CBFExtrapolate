#!/usr/bin/env python3
"""
Offline tuner for the CBFExtrapolate position-spring constants
(HybridQuinticSpring2D in src/smoothing.hpp).
"""
import argparse
import csv
import math
import random
import sys
from dataclasses import dataclass

LN2 = 0.69314718055994530941723212145818


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def compute_optimal_half_life(error_len, vel_delta_len, frame_period_sec,
                              user_bias_ms, near_solid_boundary,
                              min_hl=0.00035, max_hl_frac=0.22,
                              max_hl_lo=0.0012, max_hl_hi=0.0045,
                              pos_shock_div=6.0, vel_shock_div=900.0,
                              bias_div=1.2, bias_lo=0.35, bias_hi=2.5,
                              clamp_hi=0.0080):
    if near_solid_boundary:
        return 0.00035

    pos_shock = clamp(error_len / pos_shock_div, 0.0, 1.0)
    vel_shock = clamp(vel_delta_len / vel_shock_div, 0.0, 1.0)
    shock = max(pos_shock, vel_shock)
    smooth_shock = shock * shock * (3.0 - 2.0 * shock)

    max_hl = clamp(frame_period_sec * max_hl_frac, max_hl_lo, max_hl_hi)
    bias_scale = clamp(user_bias_ms / bias_div, bias_lo, bias_hi)
    auto_hl = (min_hl + (max_hl - min_hl) * smooth_shock) * bias_scale
    return clamp(auto_hl, min_hl, clamp_hi)


@dataclass
class Params:
    teleport_margin_sq: float = 9.0
    hard_reset_floor_sq: float = 2025.0
    min_hl: float = 0.00035
    max_hl_frac: float = 0.22
    bias_div: float = 1.2
    bias_lo: float = 0.35
    bias_hi: float = 2.5


@dataclass
class Spring:
    offset: tuple = (0.0, 0.0)
    velocity: tuple = (0.0, 0.0)
    prev_vel: tuple = (0.0, 0.0)
    last_rendered_pos: tuple = (0.0, 0.0)
    last_t: float = None
    bridging: bool = False
    bridge_start_t: float = 0.0
    bridge_p0: tuple = (0.0, 0.0)
    bridge_v0: tuple = (0.0, 0.0)
    bridge_a0: tuple = (0.0, 0.0)
    initialized: bool = False

    def step(self, row, p: Params):
        tx, ty = row["targetX"], row["targetY"]
        tvx, tvy = row["targetVelX"], row["targetVelY"]
        lvx, lvy = row["lookVelX"], row["lookVelY"]
        near_boundary = row["nearSolidBoundary"]
        frame_period = row["framePeriod"]
        bias_ms = row["userBiasMs"]
        now = row["tSec"]

        if not self.initialized:
            self.last_rendered_pos = (tx, ty)
            self.prev_vel = (tvx, tvy)
            self.last_t = now
            self.initialized = True
            return (tx, ty)

        dt = clamp(now - self.last_t, 0.0, 0.05)
        self.last_t = now

        pred_x = self.last_rendered_pos[0] + self.prev_vel[0] * dt
        pred_y = self.last_rendered_pos[1] + self.prev_vel[1] * dt
        err_x, err_y = pred_x - tx, pred_y - ty
        err_sq = err_x * err_x + err_y * err_y

        one_frame_travel_sq = (tvx * tvx + tvy * tvy) * frame_period * frame_period
        hard_reset_threshold_sq = max(p.hard_reset_floor_sq,
                                      one_frame_travel_sq * p.teleport_margin_sq)

        if err_sq > hard_reset_threshold_sq:
            self.offset = (0.0, 0.0)
            self.velocity = (0.0, 0.0)
            self.prev_vel = (tvx, tvy)
            self.last_rendered_pos = (tx, ty)
            self.bridging = False
            return (tx, ty)

        hl_x = compute_optimal_half_life(
            abs(err_x), abs(tvx - self.prev_vel[0]), frame_period, bias_ms,
            near_boundary, min_hl=p.min_hl, max_hl_frac=p.max_hl_frac,
            bias_div=p.bias_div, bias_lo=p.bias_lo, bias_hi=p.bias_hi)
        hl_y = compute_optimal_half_life(
            abs(err_y), abs(tvy - self.prev_vel[1]), frame_period, bias_ms,
            near_boundary, min_hl=p.min_hl, max_hl_frac=p.max_hl_frac,
            bias_div=p.bias_div, bias_lo=p.bias_lo, bias_hi=p.bias_hi)
        hl_combined = compute_optimal_half_life(
            math.sqrt(err_sq), math.hypot(tvx - self.prev_vel[0], tvy - self.prev_vel[1]),
            frame_period, bias_ms, near_boundary, min_hl=p.min_hl,
            max_hl_frac=p.max_hl_frac, bias_div=p.bias_div, bias_lo=p.bias_lo,
            bias_hi=p.bias_hi)

        if err_sq > 0.0025 and not self.bridging and dt > 1e-7 and not near_boundary:
            self.bridge_start_t = now - dt
            self.bridge_p0 = self.last_rendered_pos
            self.bridge_v0 = self.prev_vel
            inv_dt = 1.0 / dt
            self.bridge_a0 = ((tvx - self.prev_vel[0]) * inv_dt,
                              (tvy - self.prev_vel[1]) * inv_dt)
            self.bridging = True

        bridge_span = max(hl_combined * 1.35, 0.0005)
        used_bridge = False
        if self.bridging and not near_boundary:
            elapsed = now - self.bridge_start_t
            if elapsed < bridge_span and dt > 1e-7:
                u = elapsed / bridge_span
                acc_x = (lvx - tvx) * 240.0
                acc_y = (lvy - tvy) * 240.0
                bx, by = _quintic_hermite(self.bridge_p0, self.bridge_v0,
                                          self.bridge_a0, (tx, ty), (tvx, tvy),
                                          (acc_x, acc_y), u, bridge_span)
                self.offset = (bx - tx, by - ty)
                self.last_rendered_pos = (bx, by)
                self.prev_vel = (tvx, tvy)
                used_bridge = True
            else:
                self.bridging = False
                self.offset = (self.last_rendered_pos[0] - tx,
                               self.last_rendered_pos[1] - ty)
        elif near_boundary:
            self.bridging = False

        if used_bridge:
            return self.last_rendered_pos

        off_sq = self.offset[0] ** 2 + self.offset[1] ** 2
        if off_sq > 1e-12 and dt > 0.0:
            hl_x = max(hl_x, 0.00035)
            hl_y = max(hl_y, 0.00035)
            om_x, om_y = LN2 / hl_x, LN2 / hl_y
            exp_x, exp_y = math.exp(-om_x * dt), math.exp(-om_y * dt)
            temp_x = (self.velocity[0] + self.offset[0] * om_x) * dt
            temp_y = (self.velocity[1] + self.offset[1] * om_y) * dt
            vel_x = (self.velocity[0] - temp_x * om_x) * exp_x
            vel_y = (self.velocity[1] - temp_y * om_y) * exp_y
            off_x = (self.offset[0] + temp_x) * exp_x
            off_y = (self.offset[1] + temp_y) * exp_y
            self.velocity = (vel_x, vel_y)
            self.offset = (off_x, off_y)
        else:
            self.offset = (0.0, 0.0)
            self.velocity = (0.0, 0.0)

        smoothed = (tx + self.offset[0], ty + self.offset[1])
        self.last_rendered_pos = smoothed
        self.prev_vel = (tvx, tvy)
        return smoothed


def _quintic_hermite(p0, v0, a0, p1, v1, a1, t, T):
    if T <= 1e-9:
        return p1
    t = clamp(t, 0.0, 1.0)
    t2, t3, t4, t5 = t * t, t ** 3, t ** 4, t ** 5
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


def load_rows(path, player):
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


def score(rows, params: Params, jerk_weight=1.0, lag_weight=1.0):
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

    lag_sq_sum = sum((smoothed_xs[i] - target_xs[i]) ** 2 +
                     (smoothed_ys[i] - target_ys[i]) ** 2 for i in range(n))
    lag = lag_sq_sum / n

    jerk_sum = 0.0
    for i in range(2, n):
        jx = smoothed_xs[i] - 2 * smoothed_xs[i - 1] + smoothed_xs[i - 2]
        jy = smoothed_ys[i] - 2 * smoothed_ys[i - 1] + smoothed_ys[i - 2]
        jerk_sum += jx * jx + jy * jy
    jerk = jerk_sum / (n - 2)

    combined = jerk_weight * jerk + lag_weight * lag
    return combined, jerk, lag


PARAM_FIELDS = ["teleport_margin_sq", "hard_reset_floor_sq", "min_hl",
                "max_hl_frac", "bias_div", "bias_lo", "bias_hi"]
PARAM_BOUNDS = {
    "teleport_margin_sq": (2.0, 36.0),
    "hard_reset_floor_sq": (400.0, 4000.0),
    "min_hl": (0.0001, 0.001),
    "max_hl_frac": (0.08, 0.40),
    "bias_div": (0.6, 2.4),
    "bias_lo": (0.15, 0.5),
    "bias_hi": (1.5, 4.0),
}


def random_params(rng):
    return Params(**{f: rng.uniform(*PARAM_BOUNDS[f]) for f in PARAM_FIELDS})


def evolve_search(rows, rng, iterations, jerk_weight, lag_weight, seed_params=None):
    if seed_params is None:
        seed_params = random_params(rng)
    best = seed_params
    best_score, best_jerk, best_lag = score(rows, best, jerk_weight, lag_weight)

    sigmas = {f: 0.15 * (PARAM_BOUNDS[f][1] - PARAM_BOUNDS[f][0]) for f in PARAM_FIELDS}
    window = 10
    successes_in_window = 0
for i in range(1, iterations + 1):
candidate_kwargs = {}
for f in PARAM_FIELDS:
lo, hi = PARAM_BOUNDS[f]
val = getattr(best, f) + rng.gauss(0.0, sigmas[f])
candidate_kwargs[f] = clamp(val, lo, hi)
candidate = Params(**candidate_kwargs)
s, j, l = score(rows, candidate, jerk_weight, lag_weight)
if s < best_score:
best, best_score, best_jerk, best_lag = candidate, s, j, l
successes_in_window += 1
if i % window == 0:
success_rate = successes_in_window / window
factor = 1.22 if success_rate > 0.2 else (1.0 / 1.22)
for f in PARAM_FIELDS:
sigmas[f] *= factor
successes_in_window = 0
return best, best_score, best_jerk, best_lag
def main():
ap = argparse.ArgumentParser(description=doc,
formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("csv_path")
ap.add_argument("--player", type=int, default=0, help="0 = player 1, 1 = player 2")
ap.add_argument("--method", choices=["random", "evolve"], default="evolve")
ap.add_argument("--trials", type=int, default=2000)
ap.add_argument("--restarts", type=int, default=8)
ap.add_argument("--jerk-weight", type=float, default=1.0)
ap.add_argument("--lag-weight", type=float, default=1.0)
ap.add_argument("--seed", type=int, default=None)
args = ap.parse_args()
rows = load_rows(args.csv_path, args.player)
if len(rows) < 30:
print(f"Only {len(rows)} rows for player {args.player} -- log a longer "
f"session before tuning.", file=sys.stderr)
if len(rows) < 3:
sys.exit(1)
defaults = Params()
default_score, default_jerk, default_lag = score(
rows, defaults, args.jerk_weight, args.lag_weight)
print(f"Loaded {len(rows)} rows for player {args.player}.")
print(f"Current smoothing.hpp defaults -> combined={default_score:.6f} "
f"(jerk={default_jerk:.6f}, lag={default_lag:.6f})")
rng = random.Random(args.seed)
best_params, best_score = defaults, default_score
best_jerk, best_lag = default_jerk, default_lag
if args.method == "random":
for _ in range(args.trials):
candidate = random_params(rng)
s, j, l = score(rows, candidate, args.jerk_weight, args.lag_weight)
if s < best_score:
best_score, best_jerk, best_lag = s, j, l
best_params = candidate
else:
iters_per_restart = max(1, args.trials // args.restarts)
for _ in range(args.restarts):
seed_params = random_params(rng)
p, s, j, l = evolve_search(rows, rng, iters_per_restart,
args.jerk_weight, args.lag_weight,
seed_params=seed_params)
if s < best_score:
best_score, best_jerk, best_lag = s, j, l
best_params = p
if best_score < default_score:
improvement = 100.0 * (1.0 - best_score / default_score)
print(f"Found {improvement:.1f}% better constants on this session:")
print(f"  kTeleportMarginSq = {best_params.teleport_margin_sq:.3f}")
print(f"  kHardResetFloorSq = {best_params.hard_reset_floor_sq:.1f}")
print(f"  minHl             = {best_params.min_hl:.6f}")
print(f"  max_hl_frac       = {best_params.max_hl_frac:.4f}")
print(f"  bias_div          = {best_params.bias_div:.4f}")
print(f"  bias_lo / bias_hi = {best_params.bias_lo:.4f} / {best_params.bias_hi:.4f}")
else:
print("No candidate beat the current defaults on this session.")
if name == "main":
main()
