"""Run the 2.5 C++ tracker in the INI plant on launch-frame plans.

The host supplies ideal localization in the launch frame for this component
test. A static obstacle overlay is scored separately in MATLAB at 100 Hz.
"""
import json
from pathlib import Path
import sys

import numpy as np
import ocl_pid21
import ocl_tracking24
from experiment import make_world

HEADER = "id,t,xR,yR,psi,v,delta,s,ey,epsi,ref,steer,acc,sent,appliedAcc,wall,end"


def drive(env, cfg, origin, full_rate):
    world, initial, idx, wheel = env
    car = world.agents[0]
    x, y, yaw = cfg["pose"]
    lr = cfg["lr"]
    # Grid alignment is available only to the simulator, never the planner.
    a = origin[2]
    rotation = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    xy = origin[:2]+rotation @ [x, y]
    initial = initial.copy()
    initial[0, idx] = [xy[0]+lr*np.cos(yaw+a), xy[1]+lr*np.sin(yaw+a), yaw+a, cfg["speed"]]
    world.reset(initial_states=initial)
    world.check_map_collision()
    if car.in_collision:
        raise ValueError("Invalid starting pose")
    tuning = ocl_pid21.Tuning()
    for key in ("steer", "pi", "lr", "Ts", "accel"):
        setattr(tuning, key, cfg[key])
    tuning.pid = [0., 0., 0.]
    tuning.s0 = 0.
    controller = ocl_tracking24.Tracker(tuning, cfg["path"], cfg["schedule"])
    schedule = np.asarray(cfg["schedule"])
    speeds = np.asarray(cfg["v"])
    stride = round(cfg["Ts"]/cfg["dt"])
    assert stride == 4 and cfg["delay"] in (0, 1)
    queue = [np.zeros(2) for _ in range(cfg["delay"])]
    done = False
    log = []
    for j in range(10001):
        cx, cy, heading, vx = car.state[idx]
        cx, cy = rotation.T @ (np.array([cx, cy])-origin[:2])
        psi = heading-a
        obs = [cx, cy, psi, vx]
        if not np.isfinite(obs).all():
            raise RuntimeError("Invalid state")
        final = bool(car.in_collision or done or j == 10000)
        control = j % stride == 0
        if control or final:
            s, ey, epsi = controller.project(*obs)
            final = final or s >= schedule[-1, 0]-1.e-8
            if not final:
                target = np.interp(s, schedule[:, 0], speeds)
                step = controller.step(*obs, target, car.state[wheel])
                queue.append(np.asarray(step[3:]))
                applied = queue.pop(0)
        if full_rate or control or final:
            entry = [j*.01, cx-lr*np.cos(psi), cy-lr*np.sin(psi), psi, vx, car.state[wheel]]
            entry += [s, ey, epsi] if control or final else [np.nan]*3
            entry += [target, *step[3:]] if control and not final else [np.nan]*3
            entry += list(applied) if not final else [np.nan]*2
            log.append([*entry, int(car.in_collision), int(final)])
        if final:
            break
        done = bool(world.step(applied[None, :])["terminated"])
    print(cfg["id"], "elapsed", j*.01, "station", s, "physical wall", car.in_collision)
    return np.array(log)


def main(repo, group):
    folder = repo/"results/planning"
    origin = np.loadtxt(repo/"data/RCA2/advanced/lap.csv", delimiter=",", max_rows=1)[1:4]
    env = None
    if group not in ("lines", "detours", "all"):
        raise ValueError("Expected lines, detours or all")
    for kind in ("lines", "detours"):
        if group not in ("all", kind):
            continue
        plans = json.loads((folder/f"{kind}.json").read_text())
        with (folder/f"{kind}.csv").open("w", newline="") as stream:
            print(HEADER, file=stream)
            for cfg in plans:
                if env is None:
                    env = make_world(dict(cfg, x0=[0., 0., 0., 0.]))
                data = drive(env, cfg, origin, kind == "detours")
                np.savetxt(stream, data, fmt=cfg["id"]+","+",".join(["%.13g"]*data.shape[1]))


if __name__ == "__main__":
    main(Path(sys.argv[1]), sys.argv[2])
