"""
INDI's actuator model (fw/drone/main/indi.c, indi.h) fitted to the drone's outdoor flights: uv run -m sw.sim.indi_fit {check,sweep,report,speed,coupling} ...

Each recording's commands are put through indi.c's own actuator estimate, reimplemented here with its constants as parameters (the servos' dead time in ticks, the horn's second-order loop wn and zeta stepped SERVO_STEPS times a tick with its slew, the motors' dead time and lag), on the thrusts and tilts flight_rt.c hands indi_sent (the settings' trims and directions, the table's newtons times the thrust scales and the battery's (V / thrust_voltage)² clamped to VOLTAGE_RANGE). check runs it against the firmware's own indi.c (flight.Incremental) at indi.c's constants. The model's accelerations are linear in the authorities and ASSEMBLY_RATIO, so for each set of actuator constants these are the least squares fit, and the actuator constants are swept on a grid. The score is the firmware's: unmodeled = the low-passed gyro's change less the low-passed model's acceleration a tick before, over the airborne ticks (the motors on and hover_height_m above AIRBORNE_HEIGHT), each band's share of the measured acceleration explained (1 - residual variance over the measured's, zero-phase band-passes), the fit weighting the bands BANDS[:3] equally. Pitch's authority multiplies the summed forward thrust (N, thrust times the sine of the tilt), roll's the left's vertical thrust less the right's, yaw's the right's forward thrust less the left's.

report also gives what the fit leaves: the raw unmodeled acceleration's spectrum (the gyro's difference less the model's, no low-pass), and the measured acceleration's response to the modeled one on the PRBS H(f) = S_zy / S_zm (Welch cross-spectra with the instrument z), whose departure from 1 times the low-pass and the actuators is the loop gain full-share INDI closes on itself (|F A (H - 1)| must stay under 1). speed fits the speed moment on the unmodeled acceleration's low band; coupling the rotors' gyroscopics (flip.c gyro_ff's term) around rolls.

2026-12-05, sweep pitch --fine (the PRBS's instrumental shares plus today's closed-loop shares): the servos 3 ticks dead, wn 30, zeta 0.87, slew 3.0 rad/s, a 1.2 degree deadband (the plant's servo_deadband), pitch authority 6.63 with ASSEMBLY_RATIO 0.20; wn 27.5-32.5, zeta 0.8-1.0, slew 2.5-3.5 score within 0.02. Instrumental shares 0.77 / 0.97 / 0.97 in 0.3-1.5 / 1.5-4 / 4-10 Hz against indi.c's 0.79 / 0.89 / 0.33 (H at 4-10 Hz 0.94 at +5 degrees against 1.06 at +58); held out (2026-11-15's hovers and burst) 0.61 / 0.83 / 0.74 / 0.21 against 0.47 / 0.91 / 0.27 / -0.55 with 10+ Hz last. Full-share INDI's loop gain |F A (H - 1)| at the 8 Hz low-pass is 0.6 at most to 9 Hz, against 1.07-2.3 over 4-11 Hz with indi.c's constants. Roll: the motors 2 ticks dead with 40 ms of lag, authority 10.76. The speed moment is -4.5 to -5.7 rad/s² per m/s of forward ground speed in 0.1-1.5 Hz on four flights and -6.2 to -7.7 with the steady legs in (0-1.5 Hz on 21:24, 21:35 and 21:48, 4.7-6.0 degrees of tilt per m/s), separable from the authority only by frequency (the closed loop's tilt follows the speed). The rotors' gyroscopics fit +3.6 to +4.6 (flip.c gyro_ff 8.86) and explain under 0.1 of the pitch left during rolls.
"""

import argparse
import itertools
import json
import math
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.signal import butter, csd, filtfilt, lfilter, lfilter_zi, welch

from sw.flight_log import read_flight, recording, settings
from sw.sim import flight as F

DT = 0.01
SERVO_STEPS = 4
VOLTAGE_RANGE = 0.15
AIRBORNE_HEIGHT = 0.3
# indi.c and indi.h as of 2026-12-05.
CURRENT = {"servo_delay": 6, "wn": 37.5, "zeta": 0.87, "slew": 4.97, "deadband": 0.0, "motor_delay": 4, "tau": 0.035, "filter_hz": 8.0, "filter_order": 2}
CURRENT_GAINS = {"roll": [8.0], "pitch": [8.68, 0.106], "yaw": [11.35]}
LIMIT = {"roll": 40.0, "pitch": 60.0, "yaw": 15.0}
BANDS = ((0.3, 1.5), (1.5, 4.0), (4.0, 10.0), (10.0, 50.0))
TRAINING = ("2026-12-05T20-49-16", "2026-12-05T20-50-53", "2026-12-05T20-51-59", "2026-12-05T21-08-56", "2026-12-05T20-55-44")
HELD_OUT = ("2026-11-15T06-30-27", "2026-11-15T06-58-00", "2026-11-15T07-12-25", "2026-11-15T07-13-32", "2026-11-15T05-18-14")
AXES = {"roll": 0, "pitch": 1, "yaw": 2}


def load(name):
    """A flight's on-span (the motors' first start to their last stop, which the logs hold without gaps): gyro (rad/s), tilt (rad) and thrust (N) as indi_sent gets them, and the airborne ticks."""
    path = recording(name)
    df = read_flight(path)[0].reset_index(drop=True)
    s = settings(path)
    throttle = df[["left_throttle", "right_throttle"]].to_numpy(float)
    on = np.flatnonzero((throttle > 0).all(1))
    span = slice(on[0], on[-1] + 1)
    assert (np.diff(df["sequence"].to_numpy()[span]) == 1).all(), name
    trims = np.array([s.get("left_trim", 0.0), s.get("right_trim", 0.0)])
    directions = np.array([F.MODEL["left_servo_direction"], F.MODEL["right_servo_direction"]])
    tilt = np.radians(directions * (df[["left_servo_deg", "right_servo_deg"]].to_numpy(float) - trims))
    scale = np.array([s.get("left_thrust_scale", 1.0), s.get("right_thrust_scale", 1.0)])
    volts = s.get("thrust_voltage", 0.0)
    battery = df["battery_v"].to_numpy(float)
    ratio = np.clip(battery / volts, 1 - VOLTAGE_RANGE, 1 + VOLTAGE_RANGE) ** 2 if volts > 0 else np.ones(len(df))
    thrust = np.vectorize(F.thrust)(throttle) * scale * ratio[:, None] * (throttle > 0)
    gyro = np.radians(df[["gx_deg_s", "gy_deg_s", "gz_deg_s"]].to_numpy(float))
    airborne = (throttle > 0).all(1) & (df["hover_height_m"].to_numpy(float) > AIRBORNE_HEIGHT)
    if name in UNTIL:
        airborne &= (df["esp_time_us"] - df["esp_time_us"].iloc[0]).to_numpy() / 1e6 < UNTIL[name]
    # The EKF's ground speed along the nose's heading (m/s; the speed moment's proxy: the wind is not in it).
    yaw = np.radians(df["ekf_yaw_deg"].to_numpy(float))
    forward = np.nan_to_num(np.cos(yaw) * df["ekf_north_m_s"].to_numpy(float) + np.sin(yaw) * df["ekf_west_m_s"].to_numpy(float))
    return {"forward": forward[span], "recovery": df["recovery"].fillna(0).to_numpy()[span] != 0, "name": name, "settings": s, "gyro": gyro[span], "tilt": tilt[span], "thrust": thrust[span], "airborne": airborne[span], "flip": df["flip"].fillna(0).to_numpy()[span] != 0}


def servo(goal, wn, zeta, slew, deadband=(0.0,)):
    """indi.c servo_step over a whole command series (ticks, 2), vectorized over parameter sets (wn, zeta, slew arrays of shape (P,)): the tilt and the summed swing (P, ticks, 2) and (P, ticks), with no dead time (the dead time is a shift of the goal, done after). deadband (degrees, full width; 0 is indi.c's): the horn's loop answers its position error less half of it either side, as the plant's servo_deadband (models/NOTES.md "Servo deadband")."""
    wn, zeta, slew = (np.asarray(x, float)[:, None] for x in (wn, zeta, slew))
    half = np.radians(np.broadcast_to(np.asarray(deadband, float), wn.shape[:1]))[:, None] / 2
    h = DT / SERVO_STEPS
    tilt = np.repeat(goal[None, 0], len(wn), 0)
    rate = np.zeros_like(tilt)
    tilts, swings = np.empty((len(wn),) + goal.shape), np.empty((len(wn), len(goal)))
    stiff, damp = wn * wn, 2 * zeta * wn
    for k in range(len(goal)):
        before = rate
        for step in range(SERVO_STEPS):
            error = goal[k] - tilt
            error = np.sign(error) * np.maximum(np.abs(error) - half, 0)
            rate = np.clip(rate + (stiff * error - damp * rate) * h, -slew, slew)
            tilt = tilt + rate * h
        tilts[:, k] = tilt
        swings[:, k] = ((rate - before) / DT).sum(1)
    return tilts, swings


def delayed(x, ticks):
    """x as it was ticks ago, the first value held before the start (indi_sent's first tick)."""
    return np.concatenate([np.repeat(x[:1], ticks, 0), x[: len(x) - ticks]]) if ticks else x


def motors(thrust, delay, tau):
    """indi.c motor_step on what was sent delay ticks ago, started at the first."""
    goal = delayed(thrust, delay)
    keep = math.exp(-DT / tau)
    return lfilter([1 - keep], [1, -keep], goal, axis=0, zi=keep * goal[:1])[0]


def low_pass(hz, order=2):
    return butter(order, hz / 50)


def settled(filt, x):
    """indi.c low_pass, started settled at the first input."""
    b, a = filt
    return lfilter(b, a, x, axis=0, zi=np.multiply.outer(lfilter_zi(b, a), x[0]))[0]


def regressors(tilt, swing, thrust):
    """The model's terms per axis, before the authorities (indi.c model_accel): roll's vertical difference, pitch's forward sum and swing, yaw's forward difference."""
    vertical, forward = thrust * np.cos(tilt), thrust * np.sin(tilt)
    return {"roll": [vertical[:, 0] - vertical[:, 1]], "pitch": [forward[:, 0] + forward[:, 1], -swing], "yaw": [forward[:, 1] - forward[:, 0]]}


def terms(fl, tilt, swing, constants, filt=None):
    """For one actuator estimate (tilt and swing already delayed): per axis the target (the low-passed gyro's change, rad/s²) and the low-passed regressors a tick before, as indi_update compares them; with filt None, the raw ones (no low-pass) for the spectra."""
    thrust = motors(fl["thrust"], constants["motor_delay"], constants["tau"])
    out = {}
    for axis, x in regressors(tilt, swing, thrust).items():
        gyro = fl["gyro"][:, AXES[axis]]
        g = settled(filt, gyro) if filt else gyro
        y = np.concatenate([[0], np.diff(g) / DT])
        xs = [np.concatenate([[0], (settled(filt, r) if filt else r)[:-1]]) for r in x]
        out[axis] = (y, np.array(xs))
    return out


def band_pass(lo, hi):
    return butter(2, [lo / 50, hi / 50], "band") if hi < 50 else butter(2, lo / 50, "high")


BAND_FILTERS = [band_pass(lo, hi) for lo, hi in BANDS]


def banded(fl, y, xs):
    """y and xs band-passed (zero phase over the span), kept at the airborne ticks, per band."""
    keep = fl["airborne"].copy()
    keep[:100] = False
    return [(filtfilt(b, a, y)[keep], filtfilt(b, a, xs, axis=-1)[:, keep]) for b, a in BAND_FILTERS]


def actuators(fl, constants):
    """The servo estimate for these constants, delayed."""
    tilts, swings = servo(fl["tilt"], [constants["wn"]], [constants["zeta"]], [constants["slew"]], [constants["deadband"]])
    return delayed(tilts[0], constants["servo_delay"]), delayed(swings[0], constants["servo_delay"])


def gather(flights, constants, axis, servos=None, raw=False):
    """Per flight, per band: (y, xs) at the airborne ticks; servos, each flight's undelayed servo estimate if already run; raw, the whole span's (y, xs) unbanded."""
    filt = low_pass(constants["filter_hz"], constants["filter_order"])
    out = []
    for index, fl in enumerate(flights):
        if servos is None:
            tilt, swing = actuators(fl, constants)
        else:
            tilt, swing = (delayed(x, constants["servo_delay"]) for x in servos[index])
        y, xs = terms(fl, tilt, swing, constants, filt)[axis]
        out.append((y, xs) if raw else banded(fl, y, xs))
    return out


def solve(data, weights=(1, 1, 1, 0)):
    """The gains minimizing the bands' summed residual share (each band's residual over its measured variance, pooled over the flights)."""
    rows, targets = [], []
    for band, w in enumerate(weights):
        if not w:
            continue
        y = np.concatenate([d[band][0] for d in data])
        xs = np.concatenate([d[band][1] for d in data], 1)
        norm = math.sqrt(w / (y @ y))
        rows.append(xs.T * norm)
        targets.append(y * norm)
    return np.linalg.lstsq(np.concatenate(rows), np.concatenate(targets), rcond=None)[0]


def explained(data, gains):
    """Per band: the share of the measured acceleration explained, pooled over the flights."""
    out = []
    for band in range(len(BANDS)):
        y = np.concatenate([d[band][0] for d in data])
        r = y - np.asarray(gains) @ np.concatenate([d[band][1] for d in data], 1)
        out.append(1 - (r @ r) / (y @ y))
    return out


def check(names):
    """This reimplementation against the firmware's indi.c (flight.Incremental) at its constants and each recording's authorities."""
    for name in names:
        fl = load(name)
        indi = F.Incremental(fl["settings"])
        theirs = np.zeros((len(fl["gyro"]), 3))
        for k in range(len(fl["gyro"])):
            indi.update(fl["gyro"][k], True, 3.0, 900, owned=True, dt=DT)
            theirs[k] = indi.unmodeled()
            indi.sent(fl["tilt"][k], fl["thrust"][k])
        tilt, swing = actuators(fl, CURRENT)
        mine = terms(fl, tilt, swing, CURRENT, low_pass(CURRENT["filter_hz"]))
        authority = dict(zip(AXES, F.authorities(fl["settings"])))
        worst = []
        for axis, column in AXES.items():
            y, xs = mine[axis]
            gains = [authority[axis]] + ([0.106] if axis == "pitch" else [])
            ours = np.clip(y - np.asarray(gains) @ xs, -LIMIT[axis], LIMIT[axis])
            ours[0] = 0
            # The C starts a tick later (its first update has nothing sent), so the first second is left out, as banded() does.
            worst.append(np.abs(ours - theirs[:, column])[100:].max() / theirs[:, column].std())
        print(f"{name}: largest difference over the C's standard deviation, roll {worst[0]:.1e} pitch {worst[1]:.1e} yaw {worst[2]:.1e}")


FLIGHTS = {}


def flights(names):
    for name in names:
        if name not in FLIGHTS:
            FLIGHTS[name] = load(name)
    return [FLIGHTS[name] for name in names]


# The identification flight (2026-12-05 21:21 UTC, the 3 m hold with today's settings): a PRBS added after the controller (flight_rt.c play_pattern, in the logged servo and throttle columns), both servos ±4 degrees forward and each motor ±60 throttle on independent bits, a new value every 5 ticks, 6 s played twice, seed 5. It is uncorrelated with the wind and the CoM, so it is the instrument: the fit asks the measured acceleration's cross-spectrum with it to match the model's (instrumental variables, Söderström and Stoica, "System Identification", 1989, ch. 8), which the hold's reaction to the same disturbances cannot bias.
PRBS_FLIGHT = "2026-12-05T21-21-39"
# The speed pattern (2026-12-05 21:24 UTC, the same hold): the hold point 1.5 m forward at 1 m/s and back, twice. The roll doublet ladder (21:29 UTC): ±15, 25 and 35 degrees of roll target for 0.25 s each way.
SPEED_FLIGHT = "2026-12-05T21-24-24"
DOUBLET_FLIGHT = "2026-12-05T21-29-26"
# Pitch target doublets (21:33 UTC: ±8, 12, 16 degrees for 0.25 s each way, which the hold barely followed; 21:35 UTC: ±10 and 15 for 0.7 s, to ±14-18 degrees and 0.7-1 m/s fore and aft). The 21:33 flight ends in a STOP at 0.34 m and a tip onto the nose, left out from 39.9 s.
PITCH_DOUBLETS = ("2026-12-05T21-33-45", "2026-12-05T21-35-57")
UNTIL = {"2026-12-05T21-33-45": 39.9}
PRBS = {"amplitudes": {"left_servo": 4, "right_servo": 4, "left_motor": 60, "right_motor": 60}, "hold": 0.05, "seconds": 6, "seed": 5, "repeat": 2}
# Welch segments for the cross-spectra (2 s: 0.5 Hz bins, 11 half-overlapping segments over the 12 s), and the frequencies fitted: the bands BANDS[:3], each weighted equally.
SEGMENT = 200
FIT_BAND = (BANDS[0][0], BANDS[2][1])


def pattern(fl):
    """The PRBS per tick of the flight's on-span (left servo, right servo in degrees forward; left motor, right motor in throttle), placed where its steps match the logged servo's and throttle's."""
    from sw import excite
    values = []
    for segment in excite.prbs(PRBS["amplitudes"], PRBS["hold"], PRBS["seconds"], PRBS["seed"]) * PRBS["repeat"]:
        values += [[segment.get(key, 0.0) for key in PRBS["amplitudes"]]] * segment["ticks"]
    values = np.array(values)
    logged = np.concatenate([fl["tilt"], fl["thrust"]], 1)
    steps = np.diff(logged, axis=0) / np.abs(np.diff(logged, axis=0)).std(0)
    played = np.diff(values, axis=0) / np.abs(np.diff(values, axis=0)).std(0)
    match = sum(np.correlate(steps[:, i], played[:, i], "valid") for i in range(4))
    at = int(match.argmax())
    out = np.zeros((len(fl["tilt"]), 4))
    out[at: at + len(values)] = values
    return out, slice(at, at + len(values) + 50)


def instruments(fl):
    """Per axis the PRBS's own push: pitch the summed forward tilt (rad), roll the left throttle less the right, yaw the right's forward tilt less the left's."""
    p, window = pattern(fl)
    return {"pitch": np.radians(p[:, 0] + p[:, 1]), "roll": p[:, 2] - p[:, 3], "yaw": np.radians(p[:, 1] - p[:, 0])}, window


def cross(z, x):
    f, s = csd(z, x, fs=1 / DT, nperseg=SEGMENT, noverlap=SEGMENT // 2, detrend="constant")
    return f, s


def spectra(fl, constants, axis, servos=None):
    """The instrument's cross-spectra with the measured acceleration and with each regressor, its own and the measured's spectrum, over the pattern."""
    z, window = instruments(fl)
    z = z[axis][window]
    y, xs = gather([fl], constants, axis, servos=[servos] if servos else None, raw=True)[0]
    y, xs = y[window], xs[:, window]
    f, zy = cross(z, y)
    zx = np.array([cross(z, x)[1] for x in xs])
    zz = welch(z, fs=1 / DT, nperseg=SEGMENT, noverlap=SEGMENT // 2)[1]
    yy = welch(y, fs=1 / DT, nperseg=SEGMENT, noverlap=SEGMENT // 2)[1]
    return f, zy, zx, zz, yy


def band_weights(f):
    """Each fitted band's bins weighted to an equal total."""
    w = np.zeros(len(f))
    for lo, hi in BANDS[:3]:
        inside = (f >= lo) & (f < hi)
        w[inside] = 1 / inside.sum()
    return w


def iv_solve(f, zy, zx, zz, yy):
    """The gains making the model's cross-spectrum with the instrument the measured one, each bin's error over (S_zz S_yy)^½: the relative error weighted by the coherence (the bins the PRBS drives count most)."""
    w = np.sqrt(band_weights(f) / (zz * yy))
    a = (zx * w).T
    b = zy * w
    return np.linalg.lstsq(np.concatenate([a.real, a.imag]), np.concatenate([b.real, b.imag]), rcond=None)[0]


def iv_explained(f, zy, zx, zz, yy, gains):
    """Per band: the share of the PRBS-driven acceleration the model explains (1 - |S_zy - S_zm|² / |S_zy|², summed over the band's bins), and the response measured over modeled (the median of H = S_zy / S_zm: its magnitude and phase in degrees)."""
    zm = np.asarray(gains) @ zx
    out = []
    for lo, hi in BANDS[:3]:
        inside = (f >= lo) & (f < hi)
        h = zy[inside] / zm[inside]
        out.append((1 - np.sum(np.abs(zy[inside] - zm[inside]) ** 2) / np.sum(np.abs(zy[inside]) ** 2), float(np.median(np.abs(h))), float(np.degrees(np.median(np.angle(h))))))
    return out


def score(job):
    """One servo loop (wn, zeta, slew, deadband) and motor model at every servo dead time in delays: the instrumental fit on the PRBS flight, and the closed-loop band shares at those gains of the PRBS flight, today's hovers and bursts, 2026-11-15's, the speed pattern and the roll doublets."""
    constants, axis, delays = job
    out = []
    sets = {"prbs": [PRBS_FLIGHT], "today": list(TRAINING), "11-15": list(HELD_OUT), "speed": [SPEED_FLIGHT], "doublet": [DOUBLET_FLIGHT], "pitch_doublets": list(PITCH_DOUBLETS)}
    servos = {}
    for fl in flights([n for names in sets.values() for n in names]):
        tilts, swings = servo(fl["tilt"], [constants["wn"]], [constants["zeta"]], [constants["slew"]], [constants["deadband"]])
        servos[fl["name"]] = (tilts[0], swings[0])
    for delay in delays:
        c = constants | {"servo_delay": delay}
        prbs = flights([PRBS_FLIGHT])[0]
        s = spectra(prbs, c, axis, servos[PRBS_FLIGHT])
        gains = iv_solve(*s)
        row = {"constants": c, "axis": axis, "gains": list(gains), "iv": iv_explained(*s, gains)}
        for key, names in sets.items():
            row[key] = explained(gather(flights(names), c, axis, [servos[n] for n in names]), gains)
        out.append(row)
    return out


def grid(axis, base, fine=False):
    """The sweep's jobs: the motors' dead time and lag for every axis; for pitch and yaw also the servos' dead time, loop and slew. The ranges span the bench and flight fits in models/NOTES.md and each side of today's constants."""
    motor = [(base | {"motor_delay": d, "tau": t}, axis, [base["servo_delay"]]) for d in range(1, 7) for t in (0.01, 0.015, 0.025, 0.035, 0.05, 0.07, 0.1)]
    if axis == "roll":
        return motor
    if fine:
        return [(base | {"wn": wn, "zeta": z, "slew": s, "deadband": d}, axis, list(range(2, 6))) for wn in (25, 27.5, 30, 32.5, 35, 40) for z in (0.7, 0.8, 0.87, 1.0) for s in (2.0, 2.5, 3.0, 3.5) for d in (0.9, 1.2, 1.5, 1.8, 2.4)]
    if axis == "yaw":
        return [(base | {"wn": wn, "zeta": z, "slew": s}, axis, list(range(2, 12))) for wn in (15, 20, 25, 30, 37.5, 45, 55, 70, 90) for z in (0.2, 0.3, 0.43, 0.55, 0.7, 0.87, 1.0, 1.2) for s in (3.0, 4.97, 50.0)] + motor
    return [(base | {"wn": wn, "zeta": z, "slew": s, "deadband": d}, axis, list(range(0, 8))) for wn in (12.5, 15, 17.5, 20, 25, 30, 37.5, 45) for z in (0.5, 0.7, 0.87, 1.0, 1.2, 1.5) for s in (3.0, 4.97, 50.0) for d in (0.0, 0.3, 0.6, 0.9, 1.2)] + motor


def objective(r):
    """The instrumental fit's band shares on the PRBS (which the closed loop cannot bias) plus today's hovers' and bursts' closed-loop shares in all four bands (the firmware's own criterion, the 10+ Hz band included so that the model puts no acceleration there the drone does not have)."""
    return -(sum(band[0] for band in r["iv"]) + sum(r["today"]))


def sweep(axis, workers, out, base, fine=False):
    flights([PRBS_FLIGHT, SPEED_FLIGHT, DOUBLET_FLIGHT] + list(TRAINING + HELD_OUT + PITCH_DOUBLETS))
    with Pool(workers) as pool:
        results = [r for rs in pool.map(score, grid(axis, base, fine), chunksize=1) for r in rs]
    Path(out).write_text(json.dumps(results))
    for r in sorted(results, key=objective)[:20]:
        print(axis, {k: r["constants"][k] for k in ("servo_delay", "wn", "zeta", "slew", "deadband", "motor_delay", "tau")}, "gains", np.round(r["gains"], 3), "iv", [round(b[0], 3) for b in r["iv"]], "today", np.round(r["today"], 3), "11-15", np.round(r["11-15"], 3), "pitch doublets", np.round(r["pitch_doublets"], 3))


def parse(text, base=CURRENT):
    return base | json.loads(text)


def chain(constants, gains, thrust):
    """The model's response to a unit step of common tilt command (rad, both sides) per tick, as INDI compares it (the servos' dead time and loop, the swing, the tick's shift), over the authority times the hover thrust: its frequency response is A(f), 1 at DC."""
    n = 512
    goal = np.zeros((n, 2))
    goal[1:] = 1e-3
    tilts, swings = servo(goal, [constants["wn"]], [constants["zeta"]], [50.0])
    tilt, swing = delayed(tilts[0], constants["servo_delay"]), delayed(swings[0], constants["servo_delay"])
    accel = gains[0] * thrust / 2 * np.sin(tilt).sum(1) - gains[1] * swing
    accel = np.concatenate([[0], accel[:-1]])
    impulse = np.diff(accel, prepend=0) / (gains[0] * thrust * 1e-3)
    return impulse


def response(impulse, f):
    return np.array([np.sum(impulse * np.exp(-2j * np.pi * x * DT * np.arange(len(impulse)))) for x in f])


def filter_response(hz, order, f):
    b, a = low_pass(hz, order)
    z = np.exp(-2j * np.pi * np.asarray(f) * DT)
    return np.polyval(b[::-1], z) / np.polyval(a[::-1], z)


def hover_runs(fl, least=500):
    """The flight's airborne runs of at least least ticks with no burst or recovery in them (for spectra)."""
    good = fl["airborne"] & ~fl["flip"] & ~fl["recovery"]
    good[:100] = False
    edges = np.flatnonzero(np.diff(np.concatenate([[0], good.astype(int), [0]])))
    return [slice(a, b) for a, b in zip(edges[::2], edges[1::2]) if b - a >= least]


FILTERS = ((8.0, 2), (6.0, 2), (10.0, 2), (12.0, 2), (8.0, 3), (8.0, 4), (10.0, 4), (15.0, 2))


def report(constants, gains, axis):
    """The fit's evidence for one axis at these constants and gains: the PRBS's response H(f) and full-share INDI's loop gain over it, and the raw unmodeled acceleration's spectrum through candidate low-passes."""
    prbs = flights([PRBS_FLIGHT])[0]
    f, zy, zx, zz, yy = spectra(prbs, constants, axis)
    zm = np.asarray(gains) @ zx
    h = zy / zm
    coherence = np.abs(zy) ** 2 / (zz * yy)
    thrust = np.median(prbs["thrust"][prbs["airborne"]].sum(1))
    print(f"{axis} {json.dumps({k: constants[k] for k in ('servo_delay', 'wn', 'zeta', 'slew', 'deadband', 'motor_delay', 'tau')})} gains {np.round(gains, 3).tolist()} hover thrust {thrust:.2f} N")
    if axis == "pitch":
        a = response(chain(constants, gains, thrust), f)
        print("  f Hz  coherence  |H|  phase(H) deg  |A|  |F A (H-1)| at the filters " + " ".join(f"{hz:g}/{o}" for hz, o in FILTERS))
        for k in np.flatnonzero((f >= 0.5) & (f <= 12)):
            loops = [abs(filter_response(hz, o, [f[k]])[0] * a[k] * (h[k] - 1)) for hz, o in FILTERS]
            print(f"  {f[k]:5.1f}  {coherence[k]:.2f}  {abs(h[k]):.2f}  {np.degrees(np.angle(h[k])):+5.0f}  {abs(a[k]):.2f}  " + " ".join(f"{x:.2f}" for x in loops))
    # The raw unmodeled acceleration (the gyro's difference less the model's a tick before, no low-pass) over the hovers' still runs.
    names = [n for n in TRAINING + HELD_OUT]
    psd, total = 0, 0
    for fl in flights(names):
        tilt, swing = actuators(fl, constants)
        y, xs = terms(fl, tilt, swing, constants, None)[axis]
        u = y - np.asarray(gains) @ xs
        for run in hover_runs(fl):
            fr, p = welch(u[run], fs=1 / DT, nperseg=SEGMENT)
            psd, total = psd + p * (run.stop - run.start), total + run.stop - run.start
    psd /= total
    per_radian = gains[0] * thrust
    print(f"  raw unmodeled over {total / 100:.0f} s of hover: band RMS (rad/s²), then through each low-pass as full-share INDI's command (" + ("tilt, deg" if axis == "pitch" else "rad/s²") + ")")
    bands = ((0.3, 1.5), (1.5, 4), (4, 10), (10, 20), (20, 50))
    print("  filter  " + "  ".join(f"{lo:g}-{hi:g} Hz" for lo, hi in bands) + "   phase lag at 1, 2, 4 Hz (deg), delay at 2 Hz (ms)")
    print("  none    " + "  ".join(f"{math.sqrt(psd[(fr >= lo) & (fr < hi)].sum() * (fr[1] - fr[0])):7.2f}" for lo, hi in bands))
    for hz, o in FILTERS:
        g2 = np.abs(filter_response(hz, o, fr)) ** 2
        rms = [math.sqrt((psd * g2)[(fr >= lo) & (fr < hi)].sum() * (fr[1] - fr[0])) for lo, hi in bands]
        if axis == "pitch":
            rms = [math.degrees(r / per_radian) for r in rms]
        lag = [-np.degrees(np.angle(filter_response(hz, o, [x])[0])) for x in (1, 2, 4)]
        print(f"  {hz:g}/{o}    " + "  ".join(f"{r:7.2f}" for r in rms) + f"   {lag[0]:.0f} {lag[1]:.0f} {lag[2]:.0f}  {lag[1] / 360 / 2 * 1000:.0f}")
    peaks = np.argsort(psd * (fr >= 4))[::-1][:6]
    print("  largest raw PSD bins above 4 Hz: " + ", ".join(f"{fr[k]:.1f} Hz" for k in sorted(peaks)))


def speed_moment(constants, gains):
    """Whether the pitch authority and a speed moment (rad/s² per m/s of the EKF's forward ground speed) can be told apart: on the speed flight and the bursts, the low band (0.1-1.5 Hz) of the measured acceleration fitted jointly on the model's terms and the speed, set against the PRBS's authority, and the unmodeled acceleration's share the speed explains."""
    b, a = butter(2, [0.1 / 50, 1.5 / 50], "band")
    filt = low_pass(constants["filter_hz"], constants["filter_order"])
    for name in (SPEED_FLIGHT,) + TRAINING[3:] + ("2026-11-15T07-13-32",):
        fl = flights([name])[0]
        tilt, swing = actuators(fl, constants)
        y, xs = terms(fl, tilt, swing, constants, filt)["pitch"]
        v = np.concatenate([[0], settled(filt, fl["forward"])[:-1]])
        keep = fl["airborne"].copy()
        keep[:100] = False
        low = lambda x: filtfilt(b, a, x, axis=-1)[..., keep]
        yl, xl, vl = low(y), low(xs), low(v)
        u = yl - np.asarray(gains) @ xl
        kv = (u @ vl) / (vl @ vl)
        joint = np.linalg.lstsq(np.column_stack([xl[0], xl[1], vl]), yl, rcond=None)[0]
        alone = np.linalg.lstsq(xl.T, yl, rcond=None)[0]
        r = np.corrcoef(xl[0], vl)[0, 1]
        # The speed moment's rate of change (rad/s³, 99th percentile): what an estimate lagging it by the filter costs.
        rate = np.percentile(np.abs(np.diff(kv * fl["forward"][keep])) / DT, 99)
        print(f"{name}: forward speed {np.percentile(fl['forward'][keep], 1):+.2f}..{np.percentile(fl['forward'][keep], 99):+.2f} m/s; at the PRBS's gains the speed explains {1 - ((u - kv * vl) @ (u - kv * vl)) / (u @ u):.2f} of the low band's unmodeled, k_v {kv:+.2f} rad/s² per m/s; low-band fits: model alone authority {alone[0]:.2f} swing {alone[1]:.3f}, with speed authority {joint[0]:.2f} swing {joint[1]:.3f} k_v {joint[2]:+.2f}; corr(forward thrust, speed) {r:+.2f} (variance inflation {1 / (1 - r * r):.1f}); the speed moment's 99th percentile rate {rate:.0f} rad/s³")


def coupling(constants, gains):
    """The rotors' gyroscopics in pitch: around each roll (|p| past 30 deg/s, with 0.5 s either side), the unmodeled pitch acceleration (INDI's, at these constants and gains) fitted on p (√T_right - √T_left) (flip.c gyroscopic's term, the motors' thrusts as estimated), p and a constant; flip.c's gyro_ff (8.86) is the first coefficient it assumes."""
    filt = low_pass(constants["filter_hz"], constants["filter_order"])
    for name in (DOUBLET_FLIGHT, PRBS_FLIGHT) + TRAINING[3:] + ("2026-11-15T07-13-32",):
        fl = flights([name])[0]
        tilt, swing = actuators(fl, constants)
        y, xs = terms(fl, tilt, swing, constants, filt)["pitch"]
        u = y - np.asarray(gains) @ xs
        thrust = motors(fl["thrust"], constants["motor_delay"], constants["tau"])
        p = fl["gyro"][:, 0]
        term = settled(filt, p * (np.sqrt(np.maximum(thrust[:, 1], 0)) - np.sqrt(np.maximum(thrust[:, 0], 0))))
        rolling = np.convolve(np.abs(p) > math.radians(30), np.ones(101), "same") > 0
        keep = rolling & fl["airborne"]
        keep[:100] = False
        if keep.sum() < 50:
            continue
        a = np.column_stack([term[keep], settled(filt, p)[keep], np.ones(keep.sum())])
        coef, res = np.linalg.lstsq(a, u[keep], rcond=None)[:2]
        share = 1 - np.sum((u[keep] - a @ coef) ** 2) / np.sum((u[keep] - u[keep].mean()) ** 2)
        alone = (term[keep] @ u[keep]) / (term[keep] @ term[keep])
        print(f"{name}: {keep.sum() / 100:.1f} s rolling, |p| to {np.degrees(np.abs(p[keep]).max()):.0f} deg/s, term RMS {term[keep].std():.2f}: gyroscopic coefficient {coef[0]:+.2f} (alone {alone:+.2f}), p {coef[1]:+.2f} rad/s² per rad/s, explains {share:.2f} of the unmodeled pitch there (RMS {u[keep].std():.1f} rad/s²)")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("check").add_argument("flights", nargs="*", default=list(TRAINING[:2]))
    p = sub.add_parser("sweep")
    p.add_argument("axis", choices=list(AXES))
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--out", default="indi_fit.json")
    p.add_argument("--base", default="{}", help="JSON of constants to change from indi.c's for the sweep's base")
    p.add_argument("--fine", action="store_true", help="the fine grid around the coarse sweep's best (servos only)")
    for command in ("report", "speed", "coupling"):
        p = sub.add_parser(command)
        p.add_argument("--constants", default="{}", help="JSON of constants changed from indi.c's")
        p.add_argument("--gains", type=float, nargs="+", help="pitch: authority and ASSEMBLY_RATIO; roll, yaw: authority")
        if command == "report":
            p.add_argument("axis", choices=list(AXES))
    args = parser.parse_args()
    if args.command == "check":
        check(args.flights)
    elif args.command == "sweep":
        sweep(args.axis, args.workers, args.out, CURRENT | json.loads(args.base), args.fine)
    elif args.command == "report":
        report(parse(args.constants), args.gains or CURRENT_GAINS[args.axis], args.axis)
    elif args.command == "coupling":
        coupling(parse(args.constants), args.gains or CURRENT_GAINS["pitch"])
    elif args.command == "speed":
        speed_moment(parse(args.constants), args.gains or CURRENT_GAINS["pitch"])


if __name__ == "__main__":
    main()
