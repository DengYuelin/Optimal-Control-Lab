"""Check all MATLAB-to-C++ replays before letting any tracker drive RCA2."""
import csv
import json
import sys
from pathlib import Path

import numpy as np
import ocl_pid21  # Register the shared Tuning type before importing the tracker.
import ocl_tracking24
from experiment import FIELDS, TOL, make_world


def replay(folder, cfg):
    tuning = ocl_pid21.Tuning()
    for name in ("pid", "pi", "steer", "accel", "lr", "Ts", "s0"):
        setattr(tuning, name, cfg[name])
    if cfg["speeds"] != [1.2, 2.4] or not cfg["modes"] or cfg["Ts"] != .04:
        raise ValueError("Expected two speeds and a 40 ms tracking period")

    cases = []
    for mode, counts in zip(cfg["modes"], cfg["ticks"], strict=True):
        for target, ticks in zip(cfg["speeds"], counts, strict=True):
            key = f"{mode}-{target:.1f}"
            table = np.loadtxt(folder / f"schedule-{key}.csv", delimiter=",", ndmin=2)
            if table.shape[1] != 6 or not np.isfinite(table).all():
                raise ValueError(f"Invalid gain schedule for {key}")
            tracker = ocl_tracking24.Tracker(tuning, cfg["path"], table.tolist())
            data = np.loadtxt(folder / f"samples-{key}.csv", delimiter=",", skiprows=1, ndmin=2)
            if ticks < 1 or data.shape != (ticks, 11) or not np.isfinite(data).all():
                raise ValueError(f"Invalid MATLAB samples for {key}")
            np.testing.assert_allclose(data[:, 0], np.arange(ticks)*cfg["Ts"], atol=1e-10, rtol=0)
            # Only the CG pose, vx and actual wheel angle are observations.
            tracker.reset()
            commands = np.array([tracker.step(*row[1:5], target, row[10]) for row in data])
            diff = np.abs(commands - data[:, 5:10])
            failed = np.argwhere(~np.isfinite(diff) | (diff > TOL))
            if len(failed):
                i, col = failed[0]
                raise RuntimeError(f"{key} tick {i} t={data[i,0]:.3f} {FIELDS[col]}: "
                                   f"C++ {commands[i,col]} vs MATLAB {data[i,col+5]}")
            print(f"PASS {key}, {ticks} ticks, max absolute difference {diff.max():.3g}")
            cases.append((key, target, tracker))
    return cases


def simulate(folder, cfg, cases):
    world, initial, idx, wheel = make_world(cfg)
    car = world.agents[0]
    dt = cfg["dt"]
    stride = round(cfg["Ts"] / dt)
    limit = round(40 / dt)
    columns = ("t_s", "xCG_m", "yCG_m", "yaw_rad", "vx_mps", *FIELDS, "actual_rad", "status")
    for key, target, tracker in cases:
        tracker.reset()
        world.reset(initial_states=initial.copy())
        world.check_map_collision()
        np.testing.assert_allclose(car.state[idx], initial[0, idx], atol=1e-6)
        np.testing.assert_allclose(car.state[wheel], 0., atol=1e-9)
        contact, terminated = bool(car.in_collision), False
        rows = []
        calls = 0
        for k in range(limit+1):
            if not np.isfinite(car.state).all():
                raise RuntimeError(f"{key} non-finite state at step {k}")
            obs = car.state[idx]
            actual = car.state[wheel]
            match = tracker.project(*obs)
            if contact:
                status = "contact"
            elif match[0] >= cfg["finish"]:
                status = "finished"
            elif k == limit or terminated:
                status = "timeout"
            else:
                status = "running"
            if status != "running":
                rows.append([k*dt, *obs, *match, None, None, actual, status])
                break
            if k % stride == 0:
                *match, delta, acc = tracker.step(*obs, target, actual)
                calls += 1
                action = np.array([[delta, acc]])
                if not np.isfinite(action).all():
                    raise RuntimeError(f"{key} non-finite command at step {k}")
            rows.append([k*dt, *obs, *match, delta, acc, actual, status])
            result = world.step(action)
            contact = bool(result["collisions"][0])
            terminated = bool(result["terminated"])
            if car.state[idx[3]] == 0 and obs[3] > .5:
                raise RuntimeError(f"{key} unexpected zero speed at step {k}")
        with (folder / f"{key}.csv").open("w", newline="") as f:
            writer = csv.writer(f, lineterminator="\n")
            writer.writerow(columns)
            writer.writerows(rows)
        print(f"INI {key}: {status}, {calls} C++ calls, t={k*dt:.2f} s, "
              f"s={match[0]:.4f} m, peak |ey|={max(abs(r[6]) for r in rows):.4f} m")


if __name__ == "__main__":
    root = Path(sys.argv[1])
    config = json.loads((root / "scenario.json").read_text())
    simulate(root, config, replay(root, config))
