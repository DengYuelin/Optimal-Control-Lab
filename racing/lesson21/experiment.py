"""Replay MATLAB first. Only the passing C++ module may drive the INI vehicle."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import ocl_pid21

FIELDS = ("s_m", "ey_m", "epsi_rad", "delta_rad", "a_mps2")
TOL = 1e-6


def replay(folder, cfg, controller, check_memory=False):
    reports = []
    if cfg["speeds"] != [1.2, 2.4] or len(cfg["ticks"]) != 2:
        raise ValueError("Expected both lesson 2.1 reference speeds")
    for target, expected in zip(cfg["speeds"], cfg["ticks"], strict=True):
        controller.reset()
        data = np.loadtxt(folder / f"samples-{target:.1f}.csv", delimiter=",", skiprows=1)
        if data.shape != (expected, 10) or not np.isfinite(data).all():
            raise ValueError("Missing or non-finite reference data")
        t = np.arange(expected) * cfg["Ts"]
        np.testing.assert_allclose(data[:, 0], t, atol=1e-10, rtol=0)
        # Only pose and longitudinal velocity enter step. No error, station or action.
        records = []
        for obs in data[:, 1:5]:
            result = controller.step(*obs, target)
            records.append([*result, *controller.memory()] if check_memory else result)
        records = np.array(records)
        outputs = records[:, :5]
        diff = np.abs(outputs - data[:, 5:])
        failed = np.argwhere(~np.isfinite(diff) | (diff > TOL))
        if len(failed):
            i, col = failed[0]
            raise RuntimeError(f"{target} m/s tick {i} t={t[i]:.3f} {FIELDS[col]}: "
                               f"C++ {outputs[i,col]} vs MATLAB {data[i,col+5]}")
        maxima = dict(zip(FIELDS, diff.max(axis=0)))
        if check_memory:
            ref = np.loadtxt(folder / f"memory-{target:.1f}.csv", delimiter=",")
            if ref.shape != (expected,3) or not np.isfinite(ref).all():
                raise ValueError("Missing or invalid MATLAB PID state")
            np.testing.assert_allclose(records[:,5:], ref, atol=TOL, rtol=0, equal_nan=False)
            maxima.update(zip(("lateralI", "speedI", "previous"), np.max(np.abs(records[:,5:]-ref),axis=0)))
            np.savetxt(folder / f"port-{target:.1f}.csv", np.column_stack((t, records)),
                       delimiter=",", fmt="%.17g", comments="",
                       header="t_s,s_m,ey_m,epsi_rad,delta_rad,a_mps2,lateralI,speedI,previous")
        print(f"PASS {target} m/s, {expected} ticks, max absolute errors: {maxima}")
        reports.append(dict(target=target, ticks=expected, max_abs=maxima))
    (folder / "replay.json").write_text(json.dumps(reports, indent=2) + "\n")


def make_world(cfg):
    # Import and JIT the upstream model only after fixing acceleration mode.
    from utilities.Settings import Settings as S
    S.MAP_NAME = "RCA2"
    S.MAP_SCALE = 1.0
    S.BLANK_MAP = False
    S.recalculate_paths()
    S.ENV_CAR_PARAMETER_FILE = S.CONTROLLER_CAR_PARAMETER_FILE = "sim1_car_parameters.yml"
    S.SIM_ODE_IMPLEMENTATION = "jax_pacejka"
    S.ODE_MODEL_OF_CAR_DYNAMICS = "ODE:ks_pacejka"
    S.SURFACE_FRICTION = 0.75
    S.CONTROL_DELAY = 0.0
    S.MOTOR_PID_IN_CAR_MODEL = False
    S.GLOBAL_SPEED_LIMIT = None

    from sim.f110_sim.envs.base_classes import Simulator
    from utilities.car_files.vehicle_parameters import VehicleParameters
    from utilities.lidar_simulator import LidarSimulator
    from utilities.state_utilities import (NUMBER_OF_STATES, POSE_X_IDX, POSE_Y_IDX,
                                          POSE_THETA_IDX, LINEAR_VEL_X_IDX, STEERING_ANGLE_IDX)

    seed = 12345
    lidar = LidarSimulator(seed=seed)
    lidar.set_map(S.MAP_CONFIG_FILE, ".png")
    world = Simulator(VehicleParameters(S.ENV_CAR_PARAMETER_FILE).to_dict(), 1, seed)
    world.set_map_collision_checker(lidar.scan_simulator)
    car = world.agents[0]
    dt = cfg["dt"]
    stride = round(cfg["Ts"]/dt)
    np.testing.assert_allclose([dt, car.time_step, cfg["Ts"], stride, car.car_params_array[0],
                                car.params["lr"], car.params["s_min"], car.params["s_max"]],
                               [.01, .01, .04, 4, .75, cfg["lr"], *cfg["steer"]], atol=1e-8)
    print("INI", S.MAP_CONFIG_FILE, car.car_parameter_file, car.ode_implementation,
          S.ODE_MODEL_OF_CAR_DYNAMICS, "mu", car.car_params_array[0], "dt", dt)
    x, y, yaw, v = cfg["x0"]
    obs_idx = [POSE_X_IDX, POSE_Y_IDX, POSE_THETA_IDX, LINEAR_VEL_X_IDX]
    initial = np.zeros((1, NUMBER_OF_STATES))
    initial[0, obs_idx] = [x+cfg["lr"]*math.cos(yaw), y+cfg["lr"]*math.sin(yaw), yaw, v]
    return world, initial, obs_idx, STEERING_ANGLE_IDX


def simulate(folder, cfg, controller):
    world, initial, obs_idx, wheel_idx = make_world(cfg)
    car = world.agents[0]
    dt = cfg["dt"]
    stride = round(cfg["Ts"]/dt)
    columns = ("t_s", "xCG_m", "yCG_m", "yaw_rad", "vx_mps", *FIELDS, "actual_rad", "status")
    for target in cfg["speeds"]:
        controller.reset()
        world.reset(initial_states=initial.copy())
        world.check_map_collision()
        np.testing.assert_allclose(car.state[obs_idx], initial[0, obs_idx], atol=1e-6)
        contact, terminated = bool(car.in_collision), False
        limit = round(40 / dt)
        rows = []
        calls = 0
        for k in range(limit+1):
            if not np.isfinite(car.state).all():
                raise RuntimeError(f"Non-finite state at physics step {k}")
            obs = car.state[obs_idx]
            match = controller.project(*obs)
            if contact:
                status = "contact"
            elif match[0] >= cfg["finish"]:
                status = "finished"
            elif k == limit or terminated:
                status = "timeout"
            else:
                status = "running"
            if status != "running":
                rows.append([k*dt, *obs, *match, None, None, car.state[wheel_idx], status])
                break
            if k % stride == 0:
                *match, delta, acc = controller.step(*obs, target)
                calls += 1
                action = np.array([[delta, acc]])
                if not np.isfinite(action).all():
                    raise RuntimeError("Non-finite command")
            rows.append([k*dt, *obs, *match, delta, acc, car.state[wheel_idx], status])
            result = world.step(action)
            contact = bool(result["collisions"][0])
            terminated = bool(result["terminated"])
            if car.state[obs_idx[3]] == 0 and obs[3] > .5:
                raise RuntimeError("Unexpected zero velocity, check INI dynamics")
        with (folder / f"ini-{target:.1f}.csv").open("w", newline="") as f:
            writer = csv.writer(f, lineterminator="\n")
            writer.writerow(columns)
            writer.writerows(rows)
        print(f"INI {target} m/s: {status}, {calls} C++ calls, t={k*dt:.2f} s, "
              f"s={match[0]:.4f} m, peak |ey|={max(abs(r[6]) for r in rows):.4f} m")


def make_controller(cfg):
    tuning = ocl_pid21.Tuning()
    for name in ("pid", "pi", "steer", "accel", "lr", "Ts", "s0"):
        setattr(tuning, name, cfg[name])
    return ocl_pid21.Controller(tuning, cfg["path"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["replay", "compare"])
    ap.add_argument("folder", type=Path)
    args = ap.parse_args()
    cfg = json.loads((args.folder / "scenario.json").read_text())
    controller = make_controller(cfg)
    replay(args.folder, cfg, controller, check_memory=True)
    if args.mode == "compare":
        simulate(args.folder, cfg, controller)


if __name__ == "__main__":
    main()
