"""
Tune the firmware's burst (fw/drone/main/flip.c) as flown from the GPS hold (sw/sim/flip_firmware.py) by CMA-ES, on plants that span what the bursts left uncertain: uv run -m sw.sim.tune_flip [--generations 40] [--n 64] [--workers 40] [--robust] [--out params.json]; --check params.json [--n 512] [--bands] flies a parameter set and prints the summary.

Every candidate flies the same n drawn plants (flip_firmware.uncertain: every term the burst leans on that nothing real tests, over its whole plausible range), half of them burst60 and half burst90, from the hold at 4.5 m under the 5 m ceiling. The cost counts a touch of the ground, a burst not clean, height lost past a metre, time at full throttle, a hand-back later than HANDBACK, the throttles' travel and the tilt left after the hand-back; --robust takes the worst rotor_momentum band's.
"""

import argparse
import json
import math
import multiprocessing
from pathlib import Path

import numpy as np

from sw.flight_log import parse_settings, recording, settings as recording_settings
from sw.sim import flip_firmware as FF

MODELS = Path(__file__).with_name("models")
AIRFRAME = FF.AIRFRAME
# The hold at 4.5 m under the 5 m ceiling (settings.def's and flip.h FLIP_CEILING's cap) and the burst from 4.
HIGH = {"hover_climb": 4.5, "hover_ceiling": 5.0, "flip_height": 4.0}
# The tuning climbs there faster than the drone would (the climb is not what is tuned).
FAST_CLIMB = {"hover_climb_rate": 1.0}
# Fixed motor limits (flip.c FlipParams): the full throttle range in no less than 0.12 s (about twice the motors' 0.066 s lag), at most throttle 1100 (92%).
SLEW, THROTTLE_CAP = 10000.0, 1100.0
# Searched: (name, low, high, log scale), each spanning flip_defaults' tuned value about threefold either way. The rate gains (track_roll, track_pitch, track_yaw, track_kp, brake) stop where the motors' 0.066 s lag and the slew's 0.12 s for the full range would make them chatter: a search left free took them there and the throttles swung between 200 and 1100 every 0.1 s. gyro_ff 0-16: the physics gives rotor_momentum over the pitch inertia, 3.4 at 0.018 and 9.5 at 0.05; yaw_ff 0-6: rotor_momentum over the yaw inertia, 1.8 at 0.02 and 4.5 at 0.05.
SPACE = [
    ("ref_accel", 8.0, 80.0, True), ("ref_rate", 4.0, 30.0, True), ("ref_lead", 0.0, 0.2, False), ("track_slack", 0.4, 3.0, True),
    ("track_kp", 2.0, 20.0, True), ("brake", 2.0, 25.0, True), ("max_rate", 3.0, 25.0, True), ("track_heading", 0.1, 1.5, True), ("track_roll", 4.0, 40.0, True), ("track_pitch", 1.0, 10.0, True), ("track_yaw", 1.0, 10.0, True),
    ("right_angle", 0.2, 0.6, False), ("servo_max", 0.1, 0.9, False), ("kv", 2.0, 15.0, True), ("ceiling", 0.6, 1.4, False), ("handoff_rate", 1.0, 3.0, True), ("floor", 0.2, 0.6, False),
    ("gyro_ff", 0.0, 16.0, False), ("yaw_ff", 0.0, 6.0, False), ("lift", 1.0, 2.0, False),
    ("punch", 1.2, 2.2, False), ("spin", 0.2, 1.2, False), ("catch_most", 0.8, 2.2, False),
]
FIXED = {"slew": SLEW, "throttle_cap": THROTTLE_CAP}
# A hand-back later than this (s) costs as much as a metre of height per second, and so does climbing past CLIMB_ROOM (m) over the start.
CLIMB_ROOM, HANDBACK = 0.8, 1.3
# Throttle travel through the flip (both motors' summed changes) that costs as much as a metre of height: the swings between low and high that load the ESCs.
TRAVEL = 5000.0
# The bursts tuned on, alternating batch by batch (flip_angle, degrees).
ANGLES = (60.0, 90.0)
# The robust tuning (2026-11-13): rotor_momentum anywhere from 0 to MOMENTUM_TOP (the replay's upper bound; physics gives 0.015-0.02 give or take 40%), in bands of 0.01 for the cost's worst case, and the left motor at LEFT_LOW to 1 of the right's.
MOMENTUM_TOP = 0.05
MOMENTUM_BANDS = [(0.01 * k, 0.01 * (k + 1)) for k in range(5)]
LEFT_LOW = 0.8
# Every 20 degrees the drone tilts past AFTER_TILT after the hand-back costs as much as a metre of height: the attitude controller has to bring that tilt in.
AFTER_TILT = 40.0
# The share of its angle a burst has to turn (cost); the timeout, a safety bound, stays flip_defaults' and is not searched.
TURN_SHORT = 0.9
SETTINGS = "2026-11-12T02-27-04"
BANDS = (0.0, -2.5, -5.0)


def decode(x):
    out = {}
    for (name, low, high, log), value in zip(SPACE, np.clip(x, 0, 1)):
        out[name] = math.exp(math.log(low) + (math.log(high) - math.log(low)) * value) if log else low + (high - low) * value
    return out | FIXED


def encode(params):
    return np.array([(math.log(params[name] / low) / math.log(high / low)) if log else (params[name] - low) / (high - low) for name, low, high, log in SPACE]).clip(0, 1)


def jobs(params, n, seed, settings, batch=4, flip_at=7.0, seconds=17.0, randomize="flip", airframe=AIRFRAME, robust=False, band=None, angles=ANGLES):
    """
    flip_firmware.fly jobs: n runs in batches (with randomize "flip" each batch its own draw of the untested terms), the band offset cycling through BANDS.
    robust: each batch's rotor_momentum is set across 0 to MOMENTUM_TOP (a golden-ratio sequence, so any n spreads it evenly) in place of the draw, and its left motor gives LEFT_LOW to 1 of the right's thrust (a weak left ESC, as right_thrust_gain); band (an index into MOMENTUM_BANDS) keeps rotor_momentum within that band instead.
    """
    out = []
    golden = (math.sqrt(5) - 1) / 2
    for k, start in enumerate(range(0, n, batch)):
        offset = BANDS[k % len(BANDS)]
        flown = settings | {"flip_angle": angles[k % len(angles)]}
        options = {}
        if robust or band is not None:
            spread = (seed * 0.001 + k * golden) % 1
            low, high = (0.0, MOMENTUM_TOP) if band is None else MOMENTUM_BANDS[band]
            left = 1 - (1 - LEFT_LOW) * ((seed * 0.001 + k * golden * golden) % 1)
            options = {"set": {"rotor_momentum": low + (high - low) * spread}, "airframe": {"right_thrust_gain": 1 / left}}
        out.append((flown, offset, seed + start, batch, seconds, math.radians(FF.flight.GYRO_RANGE), FF.flight.ACCEL_RANGE, flip_at, True, airframe, randomize, params, options))
    return out


def cost(rows):
    total = []
    for r in rows:
        if r["started"] is None:
            total.append(15.0)
            continue
        # A turn short of TURN_SHORT of its angle costs as much as one not clean: harness's clean allows TURN_MADE, and a hand-back before the turn is through (the timeout) would otherwise pay.
        # Over the height cap (5 m, the user's fixed limit) costs as much as touching the ground: the cap is a constraint, not a trade.
        total.append(20.0 * r["touched"] + 20.0 * (r["climbed"] > r.get("room", math.inf)) + 3.0 * (not r["clean"]) + 3.0 * (r["turned"] < TURN_SHORT * r.get("angle", 0.0)) + 2.0 * max(0.0, r["lost"] - 1.0) + r["full"] + 2.0 * max(0.0, r["climbed"] - CLIMB_ROOM) + 2.0 * max(0.0, r["handed"] - HANDBACK) + r["travel"] / TRAVEL + max(0.0, r["after_tilt"] - AFTER_TILT) / 20)
    return float(np.mean(total))


def robust_cost(rows):
    """The worst rotor_momentum band's mean cost, plus half the mean over all: the flip has to hold across the band nothing real has pinned down, not on average."""
    bands = {}
    for r in rows:
        index = min(len(MOMENTUM_BANDS) - 1, int(r["momentum"] / (MOMENTUM_TOP / len(MOMENTUM_BANDS))))
        bands.setdefault(index, []).append(r)
    return max(cost(group) for group in bands.values()) + 0.5 * cost(rows)


def evaluate(pool, candidates, n, seed, settings, build=None, **options):
    """Each candidate's cost and rows on the same n plants: flip_firmware.fly jobs from jobs(), or from build(params, n, seed) (--prepared: a recorded flight's plant)."""
    batches = [build(c, n, seed) if build else jobs(c, n, seed, settings, **options) for c in candidates]
    flat = [job for b in batches for job in b]
    results = pool.map(FF.fly, flat, chunksize=1)
    out, i = [], 0
    for b in batches:
        rows = []
        for job, batch_rows in zip(b, results[i:i + len(b)]):
            for r in batch_rows:
                r["momentum"] = job[12].get("set", {}).get("rotor_momentum", math.nan)
                r["angle"] = job[0]["flip_angle"]
                r["room"] = min(job[0].get("hover_ceiling", 5.0), 5.0) - job[0].get("hover_climb", 0.0) - 0.3
            rows += batch_rows
        i += len(b)
        out.append((robust_cost(rows) if options.get("robust") else cost(rows), rows))
    return out


def summary(rows):
    started = [r for r in rows if r["started"] is not None]
    lost = np.array([r["lost"] for r in started])
    full = np.array([r["full"] for r in started])
    peak = np.array([r["peak_current"] for r in started])
    mean = np.array([r["mean_current"] for r in started])
    climbed = np.array([r["climbed"] for r in started])
    rates = np.array([r["rates"] for r in started])
    turned = np.array([r["turned"] for r in started])
    handed = np.array([r["handed"] for r in started])
    travel = np.array([r["travel"] for r in started])
    past90 = np.array([r["past90"] for r in started])
    after = np.array([r["after_tilt"] for r in started])
    return (f"past 90 deg {np.median(past90):.2f} s median (90th {np.percentile(past90, 90):.2f}); tilt after the hand-back median {np.median(after):.0f} deg (90th {np.percentile(after, 90):.0f}, max {after.max():.0f}); throttle travel {np.median(travel):.0f} median (90th {np.percentile(travel, 90):.0f}); turned {np.median(turned):.0f} deg median; peak rates roll/pitch/yaw median {np.median(rates, 0).round(0)} deg/s (90th {np.percentile(rates, 90, axis=0).round(0)}); climbed median {np.median(climbed):.2f} m (max {climbed.max():.2f}), handed back at {np.median(handed):.2f} s median (90th {np.percentile(handed, 90):.2f}); {len(started)} of {len(rows)} started; clean {np.mean([r['clean'] for r in started]) * 100:.1f}%, touched {np.mean([r['touched'] for r in started]) * 100:.1f}%, tip cut {np.mean([r['tipped'] for r in started]) * 100:.1f}%; "
            f"height lost median {np.median(lost):.2f} m, 90th {np.percentile(lost, 90):.2f}, worst {lost.max():.2f}; at full throttle median {np.median(full):.2f} s, max {full.max():.2f}; current peak median {np.median(peak):.0f} A (max {peak.max():.0f}), mean {np.median(mean):.1f} A (max {mean.max():.1f})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--generations", type=int, default=40)
    parser.add_argument("--n", type=int, default=64)
    parser.add_argument("--population", type=int, default=16)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--start", type=Path, help="a parameter file to start from (default flip.c's flip_defaults)")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--check", type=Path, help="fly this parameter file on --n fresh plants and print the summary instead of tuning")
    parser.add_argument("--seed", type=int, default=20000)
    parser.add_argument("--sigma", type=float, default=0.2, help="CMA-ES's starting step, as a share of each parameter's range")
    parser.add_argument("--randomize", choices=("flip", "wide", "none"), default="flip", help="with --check: the plants (flip_firmware.py --randomize)")
    parser.add_argument("--airframe", default=AIRFRAME, help="with --check: the plant's airframe")
    parser.add_argument("--set", default="", help="settings on top, name=value,... (flip_angle=60 flies every run at 60 degrees)")
    parser.add_argument("--bands", action="store_true", help="with --check: --n runs in each rotor_momentum band (MOMENTUM_BANDS), the left motor at LEFT_LOW to 1 of the right's, a summary per band")
    parser.add_argument("--prepared", type=Path, help="tune on a recorded flight's plant instead (a sw/sim/burst_closed.py prepare file): its settings as flown under --set, from the ground through its hold, the bursts alternating over ANGLES or --set's flip_angle")
    parser.add_argument("--thrust-gain", type=float, nargs="+", default=[1.0], help="with --prepared: the plant's motors this much stronger than the stand's table; several spread the runs across them")
    parser.add_argument("--draws", default="{}", help="with --prepared: the plant's terms drawn per run, {term: [low, high]}")
    parser.add_argument("--robust", action="store_true", help="tune for the worst rotor_momentum band (robust_cost) over 0 to MOMENTUM_TOP with the left motor at LEFT_LOW to 1")
    args = parser.parse_args()
    extra = parse_settings(args.set)
    settings = None if args.prepared else recording_settings(recording(SETTINGS)) | FF.FLIGHT | HIGH | FAST_CLIMB | extra
    angles = (extra["flip_angle"],) if "flip_angle" in extra else ANGLES
    build = None
    if args.prepared:
        from sw.sim import burst_closed as BC
        harness, plant, flown, options, ranges, flip_at, _ = BC.setup(args.prepared)
        draws = json.loads(args.draws)

        def build(params, n, seed):
            # Half of the runs at each angle, every candidate on the same plants.
            gains = args.thrust_gain
            return [job for k, angle in enumerate(angles) for i, gain in enumerate(gains) for job in BC.jobs(harness, plant, flown, options, ranges, flip_at, n // (len(angles) * len(gains)), extra | {"flip_angle": angle}, draws, seed + 100 * k + 10 * i, params, gain)]
    defaults = {name: getattr(FF.DEFAULTS, name) for name, *_ in FF.Params._fields_}
    # Forked workers (burst_closed.pool_of): --prepared's setup patches flip_firmware in this process.
    with multiprocessing.get_context("fork").Pool(args.workers) as pool:
        if args.check:
            params = defaults | json.loads(args.check.read_text())
            if args.bands:
                for band, (low, high) in enumerate(MOMENTUM_BANDS):
                    value, rows = evaluate(pool, [params], args.n, args.seed, settings, randomize=args.randomize, airframe=args.airframe, band=band, angles=angles)[0]
                    print(f"{args.check} rotor_momentum {low:.2f}-{high:.2f}: cost {value:.3f}; {summary(rows)}", flush=True)
                return
            value, rows = evaluate(pool, [params], args.n, args.seed, settings, build=build, randomize=args.randomize, airframe=args.airframe, angles=angles)[0]
            print(f"{args.check}: cost {value:.3f}; {summary(rows)}")
            return
        import cma
        start = defaults | (json.loads(args.start.read_text()) if args.start else {})
        for name, low, high, _ in SPACE:
            start[name] = min(max(start[name], low), high)
        strategy = cma.CMAEvolutionStrategy(encode(start), args.sigma, {"bounds": [0, 1], "popsize": args.population, "seed": 1, "verbose": -9})
        for generation in range(args.generations):
            xs = strategy.ask()
            # Every generation flies fresh plants, so the result generalizes rather than fitting one set.
            results = evaluate(pool, [decode(x) for x in xs], args.n, args.seed + 1000 * generation, settings, build=build, robust=args.robust, angles=angles)
            strategy.tell(xs, [r[0] for r in results])
            mean_params = decode(strategy.mean)
            print(f"generation {generation}: best {min(r[0] for r in results):.3f}, median {np.median([r[0] for r in results]):.3f}; {summary(results[int(np.argmin([r[0] for r in results]))][1])}", flush=True)
            if args.out:
                args.out.write_text(json.dumps({k: round(v, 4) for k, v in mean_params.items()}, indent=1) + "\n")


if __name__ == "__main__":
    main()
