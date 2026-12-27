"""Validate two C++ predictors, then collect independent INI steering reversals."""
import csv
import json
import sys
from pathlib import Path

import numpy as np
import ocl_dynamics23 as dyn
from experiment import make_controller, make_world, replay


def validate(folder, cfg, models):
    for m in models:
        for v, d in ((-1., 0.), (np.nan, 0.), (1., np.inf)):
            with np.testing.assert_raises(ValueError):
                m.step(v, d)
        m.step(2.4, .3)
        m.reset()
        np.testing.assert_equal(m.step(2.4, 0.), (0., 0.))
    for name in ("ini", "servo20"):
        for speed in cfg["speeds"]:
            ref = np.loadtxt(folder / f"reference-{name}-{speed:.1f}.csv", delimiter=",")
            if not np.isfinite(ref).all() or len(ref) < 2:
                raise ValueError("Invalid reference")
            for m in models:
                m.reset()
            result = np.array([[*models[0].step(v, d), *models[1].step(v, d)]
                               for v, d in ref[:, :2]])
            np.testing.assert_allclose(result, ref[:, 2:], atol=1e-9, rtol=0)
            print(f"PASS {name} {speed:.1f} m/s, {len(ref)} steps, "
                  f"max abs diff {np.max(np.abs(result-ref[:, 2:])):.3g}")


def collect(folder, cfg, models):
    from utilities.state_utilities import ANGULAR_VEL_Z_IDX, LINEAR_VEL_Y_IDX

    world, initial, idx, wheel = make_world(cfg)
    pid = make_controller(cfg)
    car = world.agents[0]
    dt = cfg["dt"]
    stride = round(cfg["Ts"] / dt)
    rows = []
    for speed in cfg["speeds"]:
        for amplitude in (.06, .32):
            # Rolling start on the RCA2 straight. Give the longitudinal PI
            # its usual speed reference. Impose a known steering sequence.
            start = initial.copy()
            start[0, idx[3]] = speed
            world.reset(initial_states=start)
            world.check_map_collision()
            np.testing.assert_allclose(car.state[idx], start[0, idx], atol=1e-6)
            np.testing.assert_allclose(car.state[[wheel, LINEAR_VEL_Y_IDX, ANGULAR_VEL_Z_IDX]],
                                       0., atol=1e-9)
            pid.reset()
            for model in models:
                model.reset()
            for k in range(141):
                state = car.state
                if not np.isfinite(state).all() or car.in_collision:
                    raise RuntimeError(f"Invalid state or collision at {k*dt:g} s")
                x, y, psi, vx = state[idx]
                delta = state[wheel]
                if k % stride == 0 and k < 140:
                    *_, acc = pid.step(x, y, psi, vx, speed)
                    # At 10 ms per step: straight, left, right, left, straighten.
                    sign = int(20 <= k < 40) - int(40 <= k < 80) + int(80 <= k < 100)
                    turn = amplitude*sign
                estimate = [*models[0].step(vx, delta), *models[1].step(vx, delta)]
                rows.append([speed, amplitude, k*dt, x, y, psi, vx, delta, state[LINEAR_VEL_Y_IDX],
                             state[ANGULAR_VEL_Z_IDX], *estimate,
                             turn if k < 140 else None, acc if k < 140 else None])
                if k < 140:
                    result = world.step(np.array([[turn, acc]]))
                    if result["terminated"] or result["collisions"][0]:
                        raise RuntimeError("Pulse did not finish")
            print(f"INI steering test {speed:.1f} m/s, ±{amplitude:.2f} rad passed")
    with (folder / "steering-pulses.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(("target", "amplitude", "time", "xCG", "yCG", "yaw", "vx", "wheel",
                         "vy", "yawRate", "linearVy", "linearRate", "boundedVy", "boundedRate",
                         "command", "acceleration"))
        writer.writerows(rows)


def main(folder):
    cfg = json.loads((folder / "scenario.json").read_text())
    params = json.loads((folder / "tires.json").read_text())
    q = dyn.TireModel()
    for field in ("lf", "lr", "m", "Iz", "minV", "dt", "C", "limit"):
        setattr(q, field, params[field])
    models = [dyn.Predictor(q, False), dyn.Predictor(q, True)]
    replay(folder, cfg, make_controller(cfg))
    validate(folder, cfg, models)
    collect(folder, cfg, models)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
