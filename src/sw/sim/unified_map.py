"""The unified plant by maximum a posteriori multiple shooting: the drone's logged commands replayed through the plant (rates and attitude reset to the log every EVERY s), every term under a physical prior (mean, spread), CMA-ES over all of them on all cores, a least-squares polish, the posterior's spread from the curvature, and each window's error before and after, training and held out. python unified_map.py OUT.json [TERMS]"""
import json, math, multiprocessing, sys, time
import numpy as np
import cma
from scipy.optimize import least_squares
from sw.sim import burst_replay as B

AIRFRAME = "airframe_2026-12-05_prbs.json"
EVERY = 0.2
# The 11-12 flip cropped before its tumble (the gyro near clipping, the drone near the ground).
TRAIN = ["2026-11-12T02-27-04:9.59:11.30", "2026-11-15T07-02-48:11.47:14.31", "2026-12-05T20-55-44:8.56:9.75", "2026-12-05T21-08-56:6.34:8.70",
         "2026-12-05T21-29-26:12.6:14.6", "2026-12-05T21-29-26:16.6:18.6", "2026-12-05T21-29-26:20.6:22.6",
         "2026-12-05T21-21-39:21:23", "2026-12-05T21-21-39:25:27", "2026-12-05T21-21-39:29:31",
         "2026-12-05T22-06-50:3.3:5.0", "2026-12-05T22-06-50:11.4:12.9",
         "2026-12-05T21-35-57:13.3:15.3", "2026-12-05T21-35-57:20.1:22.1", "2026-12-05T21-24-24:13.5:15.5", "2026-12-05T22-45-54:14:16", "2026-12-05T22-45-54:18:20"]
HELD = ["2026-11-15T07-13-32:12.63:14.97", "2026-12-05T21-29-26:14.6:16.6", "2026-12-05T21-29-26:18.6:20.6", "2026-12-05T21-29-26:22.6:24.6",
        "2026-12-05T21-21-39:23:25", "2026-12-05T21-21-39:27:29", "2026-12-05T21-21-39:31:33",
        "2026-12-05T21-35-57:16.7:18.7", "2026-12-05T21-35-57:23.5:25.5", "2026-12-05T21-24-24:20.5:22.5", "2026-12-05T22-45-54:16:18", "2026-12-05T22-45-54:20:22"]
# Priors: (mean, spread), and hard limits only where the plant's numerics need them.
PRIORS = {"rotor_momentum": (0.015, 0.003), "servo_delay": (0.056, 0.015), "servo_slew": (340.0, 100.0), "servo_deadband": (0.45, 0.15), "servo_wn": (37.5, 15.0), "servo_zeta": (0.87, 0.3),
          "servo_inertia": (0.0, 0.0001), "flap_lever": (0.15, 0.08), "tilt_authority": (2.0, 0.8), "link_k": (20.0, 15.0), "link_c": (0.2, 0.15), "rotor_drag_h": (0.02, 0.02), "rotor_inflow": (0.2, 0.1),
          "servo_compliance": (0.0, 0.3)}
LIMITS = {"rotor_momentum": (0.0, 0.05), "servo_delay": (0.0, 0.12), "servo_slew": (60.0, 3000.0), "servo_deadband": (0.0, 3.0), "servo_wn": (8.0, 150.0), "servo_zeta": (0.2, 3.0), "servo_inertia": (0.0, 0.003),
          "flap_lever": (-0.1, 0.5), "tilt_authority": (0.3, 5.0), "link_k": (0.5, 60.0), "link_c": (0.0, 0.6), "rotor_drag_h": (0.0, 0.1), "rotor_inflow": (0.0, 1.0), "servo_compliance": (0.0, 2.0)}
OUT = sys.argv[1]
TERMS = sys.argv[2].split(",") if len(sys.argv) > 2 else list(PRIORS)
# The data's weight: the residual scale (deg/s) at which the fit sits, and the samples thinned by their correlation time (about 50 ms of 10 ms ticks).
SIGMA, THIN = 30.0, 5
train = [B.Window(s) for s in TRAIN]
held = [B.Window(s) for s in HELD]
ALL = train + held

def overrides(x):
    o = dict(zip(TERMS, map(float, x)))
    if "servo_delay" in o: o["right_servo_delay"] = o["servo_delay"]
    if "servo_wn" in o: o["right_servo_wn"] = o["servo_wn"]
    return o

def window_error(args):
    i, x = args
    w = ALL[i]
    try:
        r = B.replay(w, B.plant(w, AIRFRAME, overrides(x)), EVERY)
        e = np.degrees(r - w.gyro)[w.usable].ravel()
    except Exception:
        e = np.full(3 * int(w.usable.sum()), 1000.0)
    return np.nan_to_num(e, nan=1000.0, posinf=1000.0, neginf=-1000.0)

def prior_residuals(x):
    return np.array([(v - PRIORS[k][0]) / PRIORS[k][1] for k, v in zip(TERMS, x)])

def residuals_many(pool, xs, which):
    jobs = [(i, x) for x in xs for i in which]
    out = pool.map(window_error, jobs, chunksize=1)
    n = len(which)
    return [out[j * n:(j + 1) * n] for j in range(len(xs))]

def data_residual(errors):
    return np.concatenate([e[::THIN] / SIGMA for e in errors])

def cost(errors, x):
    return float(np.sum(data_residual(errors) ** 2) + np.sum(prior_residuals(x) ** 2))

if __name__ == "__main__":
    t0 = time.time()
    tr = list(range(len(train)))
    start = B.A.complete(B.A.model(AIRFRAME))
    x0 = np.array([np.clip(PRIORS[k][0], *LIMITS[k]) for k in TERMS])
    scale = np.array([PRIORS[k][1] for k in TERMS])
    with multiprocessing.get_context("fork").Pool(96) as pool:
        # CMA-ES in units of each prior's spread.
        es = cma.CMAEvolutionStrategy(np.zeros(len(TERMS)), 1.0, {"popsize": 96, "seed": 1, "verbose": -9, "bounds": [list((np.array([LIMITS[k][0] for k in TERMS]) - x0) / scale), list((np.array([LIMITS[k][1] for k in TERMS]) - x0) / scale)]})
        best = (math.inf, x0)
        for g in range(160):
            zs = es.ask()
            xs = [x0 + z * scale for z in zs]
            errs = residuals_many(pool, xs, tr)
            costs = [cost(e, x) for e, x in zip(errs, xs)]
            es.tell(zs, costs)
            i = int(np.argmin(costs))
            if costs[i] < best[0]: best = (costs[i], xs[i])
            if g % 20 == 0: print(f"generation {g}: best {best[0]:.1f} ({time.time() - t0:.0f} s)", flush=True)
        # Local polish by least squares, the Jacobian's columns in parallel.
        def resid(x):
            return np.concatenate([data_residual(residuals_many(pool, [x], tr)[0]), prior_residuals(x)])
        def jac(x):
            steps = np.maximum(np.abs(x) * 1e-3, scale * 1e-3)
            xs = [x] + [x + np.eye(len(x))[j] * steps[j] for j in range(len(x))]
            rs = [np.concatenate([data_residual(e), prior_residuals(xx)]) for e, xx in zip(residuals_many(pool, xs, tr), xs)]
            return np.column_stack([(rs[j + 1] - rs[0]) / steps[j] for j in range(len(x))])
        lo, hi = np.array([LIMITS[k][0] for k in TERMS]), np.array([LIMITS[k][1] for k in TERMS])
        sol = least_squares(resid, np.clip(best[1], lo + 1e-12, hi - 1e-12), jac=jac, bounds=(lo, hi), x_scale=scale, max_nfev=60)
        x = sol.x
        J = jac(x)
        cov = np.linalg.pinv(J.T @ J)
        sd = np.sqrt(np.clip(np.diag(cov), 0, None))
        print(f"MAP cost {2 * sol.cost:.1f} after {time.time() - t0:.0f} s")
        print(f"{'term':18} {'prior':>18} {'start (prbs)':>12} {'MAP':>10} {'± post sd':>10} {'shrink':>7}")
        for k, v, s in zip(TERMS, x, sd):
            print(f"{k:18} {PRIORS[k][0]:>9.4g} ± {PRIORS[k][1]:<6.3g} {start.get(k, 0.0):>12.4g} {v:>10.4g} {s:>10.3g} {s / PRIORS[k][1]:>7.2f}")
        ea = residuals_many(pool, [np.array([start.get(k, 0.0) for k in TERMS]), x], list(range(len(ALL))))
        for label, idx, specs in (("train", range(len(train)), TRAIN), ("held out", range(len(train), len(ALL)), HELD)):
            print(f"--- {label}: pitch RMS deg/s, prbs plant -> MAP (roll, yaw)")
            for i, s in zip(idx, specs):
                a, b = ea[0][i].reshape(-1, 3), ea[1][i].reshape(-1, 3)
                ra, rb = np.sqrt(np.mean(a ** 2, 0)), np.sqrt(np.mean(b ** 2, 0))
                print(f"  {s:34} {ra[1]:5.0f} -> {rb[1]:5.0f}   ({ra[0]:.0f}->{rb[0]:.0f}, {ra[2]:.0f}->{rb[2]:.0f})")
    json.dump({"map": dict(zip(TERMS, map(float, x))), "sd": dict(zip(TERMS, map(float, sd))), "cov": cov.tolist(), "terms": TERMS}, open(OUT, "w"), indent=1)
