"""Capture sim1 sensors on the original 2.20 collision run without changing the actor."""
import csv
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

from drive import ACTOR, BUNDLE, DATA, Course, Lab, Scenario, core, flight


def incident():
    """Use the same C++ policy, localization tape, queue and physics as lesson 2.20."""
    with (BUNDLE / "factors.csv").open() as stream:
        row = next(r for r in csv.DictReader(stream) if r["change"] == "incident")
    scene = Scenario(int(row["seed"]), float(row["mu"]), int(row["delay"]),
                     float(row["bias"]), float(row["servo"]))
    course = Course(np.loadtxt(DATA / "advanced/lap.csv", delimiter=","), True)
    lab = Lab()  # Configure INI before importing any of its sensor modules.
    states, controls = [], []

    def step(command):
        # The controller has already run. Capture exactly what reaches the
        # 10 ms plant, including repeats between two 40 ms control decisions.
        states.append(lab.car.state.copy())
        result = lab.world.step(command)
        controls.append(lab.car.control_history[-1].copy())
        return result

    tapped = SimpleNamespace(reset=lab.reset, car=lab.car, idx=lab.idx,
                             wheel=lab.wheel, world=SimpleNamespace(step=step))
    info, trace = flight(tapped, course, core.Actor(str(ACTOR)), scene, course.end)
    states.append(lab.car.state.copy())  # Terminal sample has no next command.
    old = np.genfromtxt(BUNDLE / "case_hit.csv", delimiter=",", names=True)
    if info["status"] != "contact" or len(trace) != len(old) or info["ticksLate"]:
        raise RuntimeError(f"Not the archived incident: {info}")
    errors = {}
    for key in ("t", "xCG", "yCG", "yaw", "v", "wheel", "sent", "brake"):
        np.testing.assert_allclose(trace[key], old[key], rtol=0, atol=1e-5)
        errors[key] = float(np.max(np.abs(trace[key] - old[key])))
    delivered = np.column_stack((trace.sent[:-1], trace.brake[:-1]))
    np.testing.assert_allclose(controls, np.repeat(delivered, 4, axis=0), rtol=0, atol=1e-10)
    print(f"2.20 replay: {len(trace)} states, contact at {info['seconds']:.2f} s")
    print("Maximum absolute difference from case_hit.csv:", errors)
    return lab, states, controls


def observe(lab, states, controls):
    """Sample the INI observation functions offline so scans never affect policy timing."""
    from utilities.Settings import Settings
    from utilities.car_files.vehicle_parameters import VehicleParameters
    from utilities.imu_simulator import IMUSimulator
    from utilities.lidar_simulator import LidarSimulator
    from utilities.motor_sensor_simulator import MotorSensorSimulator

    params = VehicleParameters(Settings.ENV_CAR_PARAMETER_FILE)
    dt = lab.car.time_step
    lidar = LidarSimulator(seed=12345)
    lidar.set_map(Settings.MAP_CONFIG_FILE, ".png")
    # INI feeds the *CG pose* to the scanner. The IMU configuration instead
    # measures its offset from the rear axle. Retain this distinction.
    np.testing.assert_allclose([dt, params.lr, params.wheel_radius, params.imu_x,
                                params.imu_y, lidar.lidar_x, lidar.num_beams, lidar.fov],
                               [.01, .12137, .030876, .15, 0., .27, 1080, 4.7], rtol=0, atol=1e-8)
    beams = np.arange(0, lidar.num_beams, 10)
    # Nominal beam angles. INI ray casting uses a discretized direction table.
    angles = -lidar.fov / 2 + beams * lidar.scan_simulator.get_increment()
    # Separate noise stream starting at t=0 for the entire incident.
    # Preserve the original 3.2 short-window stream and its seed exactly.
    full = LidarSimulator(seed=3801)
    full.set_map(Settings.MAP_CONFIG_FILE, ".png")
    observations, truth, scans, sequence = [], [], [], []
    for j, state in enumerate(states):
        t = j * dt
        # Same previous-state and control history as build_driver_observation.
        previous = states[j-1] if j else np.zeros_like(state)
        previous_u = controls[j-1] if j else np.zeros(2)
        imu = IMUSimulator.from_states(state, previous, dt, params)
        motor = MotorSensorSimulator.from_states(state, previous, previous_u, params, dt=dt)
        delta = controls[j][0] if j < len(controls) else np.nan
        observations.append([t, motor["wheel_speed_rear_rad_s"], imu["imu_gyro_z"],
                             imu["imu_a_x"], imu["imu_a_y"], delta])
        x, y, psi, vx = state[lab.idx]
        truth.append([t, x - params.lr*np.cos(psi), y - params.lr*np.sin(psi), psi,
                      vx, state[lab.yidx], state[lab.wheel]])
        # Keep the approach to the wall only. RNG starts on the first stored scan.
        if 1580 <= j < 1740 and j % 4 == 0:
            ranges = lidar.from_env_state(0, {"car_states": [state]})
            scans.extend([[t, a, r] for a, r in zip(angles, ranges[beams], strict=True)])
        if j % 4 == 0:
            ranges = full.from_env_state(0, {"car_states": [state]})
            sequence.extend([[t, a, r] for a, r in zip(angles, ranges[beams], strict=True)])
    return np.asarray(observations), np.asarray(truth), np.asarray(scans), np.asarray(sequence)


def main(out):
    obs, truth, scans, sequence = observe(*incident())
    if sequence.shape != (436*108, 3) or not np.isfinite(sequence).all():
        raise ValueError("Incomplete full lidar sequence")
    print("Full record range min/max (m):", sequence[:, 2].min(), sequence[:, 2].max())
    if obs.shape != (1741, 6) or truth.shape != (1741, 7) or scans.shape != (40*108, 3):
        raise ValueError("Unexpected sample count")
    if not (np.isfinite(obs[:-1]).all() and np.isfinite(obs[-1, :-1]).all()
            and np.isnan(obs[-1, -1]) and np.isfinite(truth).all() and np.isfinite(scans).all()):
        raise ValueError("Nonfinite sensor or reference sample")
    np.testing.assert_allclose(obs[:, 1] * .030876, truth[:, 4], atol=1e-9, rtol=0)
    out.mkdir(parents=True, exist_ok=True)
    for name, table, labels in [
        ("observations", obs, "t,omegaRear,gyroZ,ax,ay,deltaApplied"),
        ("truth", truth, "t,xR,yR,psi,vx,vy,delta"),
        ("scans", scans, "t,angle,range"),
        ("lap-scans", sequence, "t,angle,range"),
    ]:
        np.savetxt(out / f"{name}.csv", table, delimiter=",", header=labels,
                   fmt="%.12g", comments="")
        print(name, table.shape)
    print("Scan range min/max (m):", scans[:, 2].min(), scans[:, 2].max())


if __name__ == "__main__":
    main(Path(sys.argv[1]))
