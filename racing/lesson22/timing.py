"""Run the same C++ PID with explicit simulation and computation clocks."""
import csv
import json
import sys
from collections import deque
from pathlib import Path
from time import perf_counter_ns

import numpy as np
from experiment import make_controller, make_world, replay


def run(world_data, cfg, case, target, folder):
    world, initial, indices, wheel = world_data
    car = world.agents[0]
    dt = cfg["dt"]
    period = case["periodMs"] / 1000
    stride = round(period / dt)
    delay = round(case["delayMs"] / 1000 / dt)
    if (stride < 1 or delay < 0 or not np.allclose([stride*dt, delay*dt],
            [period, case["delayMs"]/1000], rtol=0, atol=1e-10)):
        raise ValueError("Timing must align to physics steps")
    # Update the PID integration AND difference interval. Keep the gains.
    pid = make_controller(dict(cfg, Ts=period))
    world.reset(initial_states=initial.copy())
    world.check_map_collision()
    contact = bool(car.in_collision)
    terminated = False
    held = (0., 0.)
    queue = deque([held] * delay)
    missed = False
    limit = round(40 / dt)
    rows, costs = [], []
    for k in range(limit+1):
        if not np.isfinite(car.state).all():
            raise RuntimeError("Non-finite car state")
        obs = car.state[indices]
        match = pid.project(*obs)
        state = [k*dt, *obs, *match, car.state[wheel]]
        if contact or match[0] >= cfg["finish"] or terminated or k == limit:
            status = "contact" if contact else "finished" if match[0] >= cfg["finish"] else "timeout"
            rows.append([*state, None, None, None, None, None, 0, status])
            break

        cost = None
        late = False
        if k % stride == 0:
            tic = perf_counter_ns()
            *_, delta, accel = pid.step(*obs, target)
            cost = (perf_counter_ns() - tic) / 1000  # binding + PID, microseconds
            costs.append(cost)
            # Inject a single missed deadline. No sleep, no rollback of PID state.
            if not missed and case["missAt"] is not None and match[0] >= case["missAt"]:
                late = missed = True
            else:
                held = (delta, accel)
        queue.append(held)
        applied = queue.popleft()
        rows.append([*state, delta, accel, *applied, cost, int(late), "running"])
        if not np.isfinite(applied).all():
            raise RuntimeError("Non-finite command")
        result = world.step(np.array([applied]))
        contact = bool(result["collisions"][0])
        terminated = bool(result["terminated"])
        if car.state[indices[3]] == 0 and obs[3] > .5:
            raise RuntimeError("Unexpected zero velocity")

    name = f"{case['id']}-{target:.1f}"
    with (folder / f"{name}.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(("t_s", "xCG_m", "yCG_m", "yaw_rad", "vx_mps", "s_m", "ey_m",
                         "epsi_rad", "actual_rad", "delta_rad", "a_mps2", "applied_rad",
                         "applied_mps2", "call_us", "late", "status"))
        writer.writerows(rows)
    print(f"{name:16s} {status:8s} t={k*dt:.2f} s={match[0]:.3f} calls={len(costs)} "
          f"miss={int(missed)} p50={np.median(costs):.2f} us")


def main(folder):
    cfg = json.loads((folder / "scenario.json").read_text())
    cases = json.loads((folder / "timing.json").read_text())
    replay(folder, cfg, make_controller(cfg))
    world = make_world(cfg)  # JIT once, reset vehicle and controller for each test
    for case in cases:
        for speed in cfg["speeds"]:
            run(world, cfg, case, speed, folder)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
