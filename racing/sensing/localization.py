"""3.9. Replace 2.6's noisy packets with onboard estimates, same C++ feedback."""
import csv
import json
from pathlib import Path
import sys

import numpy as np
import ocl_pid21
import ocl_tracking24
from PIL import Image
from scipy.ndimage import distance_transform_edt, binary_erosion

from experiment import make_world
from noise import check_controller, station_function


def wall_field(image):
    grey = np.asarray(Image.open(image).convert("L"))[::-1]
    wall = grey <= .35 * grey.max()
    return .05 * distance_transform_edt(~(wall & ~binary_erosion(wall)))


class Localizer:
    """Known start for tracking. Input is gyro, wheel speed, prior command and scan."""

    def __init__(self, start, field, period, seed):
        self.cloud = np.tile(start, (640 if period else 1, 1))
        self.x = np.array(start, dtype=float)
        self.rng = np.random.default_rng(seed)
        self.field = field
        self.period = period
        self.delta = 0.
        self.angle = np.linspace(-2.35, 2.35, 1080)[::30]

    def predict(self, speed, gyro, steer):
        half = .005 * gyro
        length = .01 * speed * np.sinc(half/np.pi)
        for poses in (self.cloud, self.x[None, :]):
            mid = poses[:, 2]+half
            poses[:, 0] += length*np.cos(mid)
            poses[:, 1] += length*np.sin(mid)
            poses[:, 2] += 2*half
        rate = np.clip(21.21*(steer-self.delta), -3.2, 3.2)
        self.delta = float(np.clip(self.delta+.01*rate, -.466, .434))

    def correct(self, ranges):
        if ranges is None:
            return
        # Spread in metres, metres and radians per sqrt(40 ms).
        p = self.cloud
        p += self.rng.normal(size=p.shape)*[.014, .014, .007]*np.sqrt(self.period)
        bx = .39137 + ranges*np.cos(self.angle)
        by = ranges*np.sin(self.angle)
        c, s = np.cos(p[:, 2:3]), np.sin(p[:, 2:3])
        u = np.floor((p[:, 0:1]+c*bx-s*by+24.252060)/.05).astype(int)
        v = np.floor((p[:, 1:2]+s*bx+c*by+8.117816)/.05).astype(int)
        h, w = self.field.shape
        valid = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        d = np.full(u.shape, .30)
        d[valid] = self.field[v[valid], u[valid]]
        loss = np.mean(np.minimum(.30, d)**2, axis=1)
        weight = np.exp(-4*(loss-loss.min())/.085**2)
        weight /= weight.sum()
        self.x = weight @ p  # Continuous yaw, concentrated local cluster.
        cdf = weight.cumsum()
        cdf[-1] = 1.
        idx = np.searchsorted(cdf, (np.arange(len(p))+self.rng.random())/len(p))
        self.cloud = p[idx].copy()

    def packet(self, speed):
        x, y, yaw = self.x
        return np.array([x+.12137*np.cos(yaw), y+.12137*np.sin(yaw), yaw, speed, self.delta])


def run(repo):
    folder = repo / "results/lesson-2.5"
    cfg = json.loads((folder / "scenario.json").read_text())
    params = ocl_pid21.Tuning()
    for name in ("pid", "pi", "steer", "accel", "lr", "Ts", "s0"):
        setattr(params, name, cfg[name])
    check_controller(folder, cfg, params)
    world, initial, idx, wheel = make_world(cfg)
    from utilities.Settings import Settings
    from utilities.car_files.vehicle_parameters import VehicleParameters
    from utilities.imu_simulator import IMUSimulator
    from utilities.lidar_simulator import LidarSimulator
    from utilities.motor_sensor_simulator import MotorSensorSimulator

    model = VehicleParameters(Settings.ENV_CAR_PARAMETER_FILE)
    field = wall_field(repo / "data/RCA2/RCA2.png")
    car = world.agents[0]
    station = station_function(cfg)
    rows = []
    seed = 3901
    for mode, period in [("oracle", 0), ("odom", 0), ("pf5", 5), ("pf25", 1)]:
        tracker = ocl_tracking24.Tracker(params, cfg["path"], cfg["base"])
        tracker.reset()
        lidar = LidarSimulator(seed=seed)
        lidar.set_map(Settings.MAP_CONFIG_FILE, ".png")
        world.reset(initial_states=initial.copy())
        world.check_map_collision()
        loc = Localizer(cfg["x0"][:3], field, period, seed)
        previous = np.zeros_like(car.state)
        control = np.zeros(2)
        done = False
        for j in range(4001):
            t = j*.01
            state = car.state.copy()
            truth = np.array([*state[idx], state[wheel]], dtype=float)
            s = station(*truth[:3])
            if car.in_collision or s >= cfg["finish"] or done or j == 4000:
                status = ("contact" if car.in_collision else
                          "finished" if s >= cfg["finish"] else "timeout")
                rows.append([mode, seed, t, *truth, *([None]*12), status, 0])
                print(mode, status, t, s)
                break
            # Simulator-side measurement generation. Keep the ideal orientation out.
            motor = MotorSensorSimulator.from_states(state, previous, control, model, dt=.01)
            v = motor["wheel_speed_rear_rad_s"]*model.wheel_radius
            gyro = IMUSimulator.from_states(state, previous, .01, model)["imu_gyro_z"]+.01
            if j % 4 == 0:
                # Even the sparse run samples the same scanner, discarding four in five.
                scan = lidar.from_env_state(0, {"car_states": [state]})[::30]
                update = bool(period and j//4 % period == 0)
                if update:
                    loc.correct(scan)
                packet = truth if mode == "oracle" else loc.packet(v)
                match = tracker.step(*packet[:4], cfg["target"], packet[4])
                control = np.array(match[3:])
                if not np.isfinite([*packet, *match]).all():
                    raise RuntimeError("Invalid observation or action")
            loc.predict(v, gyro, control[0])
            previous = state
            done = bool(world.step(control[None, :])["terminated"])
            if j % 4 == 0:
                rows.append([mode, seed, t, *truth, *packet, *match, control[0],
                             car.state[idx[2]], "running", int(update)])
    out = repo / "results/sensing"
    out.mkdir(exist_ok=True)
    with (out / "localization.csv").open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow("mode seed time x y yaw vx wheel xObs yObs yawObs vxObs wheelObs "
                        "sObs eyObs epsiObs turn acc applied yawNext10 status scan".split())
        writer.writerows(rows)


if __name__ == "__main__":
    run(Path(sys.argv[1]))
