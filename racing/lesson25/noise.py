"""Drive with the 2.4 C++ tracker. Only the simulator and evaluator see truth."""
import csv
import json
from pathlib import Path
import sys

import numpy as np
import ocl_pid21
import ocl_tracking24
from experiment import make_world


def check_controller(root, cfg, tuning):
    for mode in cfg["cases"]:
        schedule = cfg["schedules"].get(mode, cfg["base"])
        tracker = ocl_tracking24.Tracker(tuning, cfg["path"], schedule)
        ref = np.loadtxt(root / f"reference-{mode}.csv", delimiter=",", ndmin=2)
        if ref.shape != (cfg["counts"][mode], 11) or not np.isfinite(ref).all():
            raise ValueError("Invalid replay for " + mode)
        np.testing.assert_allclose(ref[:, 0], np.arange(len(ref))*cfg["Ts"], atol=1e-10, rtol=0)
        # MATLAB supplies only observed pose, speed and wheel, never true progress.
        result = np.array([tracker.step(*row[1:5], cfg["target"], row[5]) for row in ref])
        np.testing.assert_allclose(result, ref[:, 6:], atol=1e-6, rtol=0)
        print(f"PASS {mode}, {len(ref)} ticks, max diff {np.max(abs(result-ref[:, 6:])):.3g}")


def station_function(cfg):
    """Separate progress evaluator. Never reuse a controller's match cursor."""
    path = np.asarray(cfg["path"])
    length = np.diff(path[:, 0])
    tangent = np.diff(path[:, 1:], axis=0)/length[:, None]

    def station(x, y, yaw):
        rear = np.array([x, y]) - cfg["lr"]*np.array([np.cos(yaw), np.sin(yaw)])
        delta = rear - path[:-1, 1:]
        along = np.clip(np.sum(delta*tangent, axis=1), 0., length)
        i = np.argmin(np.sum((delta-tangent*along[:, None])**2, axis=1))
        return path[i, 0]+along[i]
    return station


def run(root, cfg, tuning):
    world, initial, idx, wheel = make_world(cfg)
    car = world.agents[0]
    station = station_function(cfg)
    stride = round(cfg["Ts"]/cfg["dt"])
    limit = round(40/cfg["dt"])
    rows = []
    for seed in cfg["seed"]:
        modes = cfg["cases"] if seed == cfg["seed"][0] else cfg["gaussian"]
        for mode in modes:
            schedule = cfg["schedules"].get(mode, cfg["base"])
            tracker = ocl_tracking24.Tracker(tuning, cfg["path"], schedule)
            tape = np.loadtxt(root / f"noise-{mode}-{seed}.csv", delimiter=",")
            if tape.shape != (limit//stride, 7) or not np.isfinite(tape).all():
                raise ValueError("Invalid noise tape")
            world.reset(initial_states=initial.copy())
            world.check_map_collision()
            np.testing.assert_allclose(car.state[idx], initial[0, idx], atol=1e-6)
            np.testing.assert_allclose(car.state[wheel], 0., atol=1e-9)
            tracker.reset()
            done = False
            for k in range(limit+1):
                if not np.isfinite(car.state).all():
                    raise RuntimeError("Invalid simulation state")
                truth = np.array([*car.state[idx], car.state[wheel]], dtype=float)
                s = station(*truth[:3])
                t = k*cfg["dt"]
                if car.in_collision:
                    status = "contact"
                elif s >= cfg["finish"]:
                    status = "finished"
                elif k == limit or done:
                    status = "timeout"
                else:
                    status = "running"
                if status != "running":
                    rows.append([mode, seed, t, *truth, *([None]*12), status])
                    break
                tick = k % stride == 0
                if tick:
                    e = tape[k//stride]
                    packet = truth + e[:5]
                    packet[:2] += e[5]*np.array([-np.sin(truth[2]), np.cos(truth[2])])
                    match = tracker.step(*packet[:4], cfg["target"], packet[4])
                    turn, acc = match[3:]
                    applied = float(np.clip(turn+e[6], *cfg["steer"]))
                    action = np.array([[applied, acc]])
                    if not np.isfinite(action).all():
                        raise RuntimeError("Non-finite action")
                result = world.step(action)
                done = bool(result["terminated"])
                if tick:
                    # yawNext10 is the scoring-only yaw one physics step after the tick.
                    rows.append([mode, seed, t, *truth, *packet, *match, applied,
                                 car.state[idx[2]], status])
                if result["collisions"][0] and not car.in_collision:
                    raise RuntimeError("Collision flag mismatch")
            print(f"INI {mode} seed {seed}, {status}, {t:.2f} s, station {s:.3f} m")
    with (root / "observations.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["mode", "seed", "time", "x", "y", "yaw", "vx", "wheel",
                         "xObs", "yObs", "yawObs", "vxObs", "wheelObs",
                         "sObs", "eyObs", "epsiObs", "turn", "acc", "applied",
                         "yawNext10", "status"])
        writer.writerows(rows)


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    config = json.loads((folder / "scenario.json").read_text())
    params = ocl_pid21.Tuning()
    for name in ("pid", "pi", "steer", "accel", "lr", "Ts", "s0"):
        setattr(params, name, config[name])
    check_controller(folder, config, params)
    run(folder, config, params)
