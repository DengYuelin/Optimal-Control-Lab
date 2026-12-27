"""Isolate the observation/command exchange period from the PID and physics clocks."""
import csv
import json
import sys
from pathlib import Path

import numpy as np

from experiment import make_controller, make_world, replay


def collect(world_data, cfg, period, target, folder):
    world, initial, idx, wheel = world_data
    car = world.agents[0]
    pid = make_controller(cfg)
    world.reset(initial_states=initial.copy())
    world.check_map_collision()
    if car.in_collision:
        raise RuntimeError("Start position is occupied")
    dt = cfg["dt"]
    stride = round(cfg["Ts"]/dt)
    exchange = round(period/1000/dt)
    assert abs(exchange*dt*1000 - period) < 1e-10
    latest = delivered = (0., 0.)
    rows = []
    status = "timeout"
    for k in range(round(40/dt)):
        exact = car.state[idx].copy()
        if not np.isfinite(exact).all():
            raise RuntimeError("Non-finite car state")
        if k % exchange == 0:
            packet = exact.copy()
            sampled = k
        if k % stride == 0:
            *_, delta, accel = pid.step(*packet, target)
            latest = (delta, accel)
            produced = k
        if k % exchange == 0:
            delivered = latest
            stamp = produced
        rows.append([k*dt, (k-sampled)*dt, (k-stamp)*dt, latest[0],
                     delivered[0], float(car.state[wheel]), int(k%stride == 0)])
        result = world.step(np.array([delivered]))
        stop = pid.project(*car.state[idx])[0]
        if result["collisions"][0]:
            status = "contact"
            break
        if stop >= cfg["finish"]:
            status = "finished"
            break
        if result["terminated"]:
            break
    log = np.array(rows)
    sample = log[:,6] > 0
    np.savetxt(folder / f"exchange-{period}-{target:.1f}.csv", log, delimiter=",",
               header="t,observationAge,commandAge,requested,sent,wheel,tick",comments="",fmt="%.12g")
    return [period,target,status,(k+1)*dt,stop,1000*log[sample,1].max(),1000*log[:,2].max()]


def main(folder):
    cfg = json.loads((folder / "scenario.json").read_text())
    replay(folder, cfg, make_controller(cfg), check_memory=True)
    world_data = make_world(cfg)
    with (folder / "exchange.csv").open("w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(["exchangeMs","target","status","seconds","stopM","oldestObsMs","oldestCmdMs"])
        for period in (10,20,30,50):
            for target in cfg["speeds"]:
                scores = collect(world_data, cfg, period, target, folder)
                print(scores)
                out.writerow(scores)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
