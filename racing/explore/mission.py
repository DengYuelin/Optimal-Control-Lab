"""3.26. One INI reset. Use the C++ exploration driver until MATLAB verifies a loop."""
from pathlib import Path
import secrets
import sys

import numpy as np
from collect import binding
from simulator import Course, Lab, ROOT
from traffic import publish, receive


def main(library: Path):
    lab = Lab()
    from utilities.Settings import Settings
    from utilities.car_files.vehicle_parameters import VehicleParameters
    from utilities.imu_simulator import IMUSimulator
    from utilities.motor_sensor_simulator import MotorSensorSimulator
    from utilities.lidar_simulator import LidarSimulator

    # This six-lap test has its own 300 s timeout. INI's default single
    # episode stops after 8000 physics steps, independently of collisions.
    Settings.EXPERIMENT_MAX_LENGTH = 30010
    driver = binding(str(library))
    # As in collect.py, only the simulator knows the starting pose.
    table = np.loadtxt(ROOT/"data/RCA2/advanced/lap.csv", delimiter=",")
    lab.reset(Course(table, True), .75)
    x0, y0, yaw0 = table[0, 1:4]
    c, s = np.cos(yaw0), np.sin(yaw0)
    scanner = LidarSimulator(seed=3110)
    scanner.set_map(Settings.MAP_CONFIG_FILE, ".png")
    model = VehicleParameters(Settings.ENV_CAR_PARAMETER_FILE)
    car = lab.car
    history = np.zeros_like(car.state)
    control = np.zeros(2)
    folder = ROOT/"results/mission"
    folder.mkdir(parents=True, exist_ok=True)
    token = secrets.token_hex(8)
    source = folder/f"{token}-in.csv"
    sink = folder/f"{token}-out.csv"
    publish(folder/"ready.txt", token, token)
    print("Mission ready", token, flush=True)
    number = 1
    # Preserve the original 216 beams and 200 extra rays straight ahead.
    front = np.arange(415, 665)
    extra = front[front % 5 != 0]
    racing = False
    while True:
        try:
            msg = receive(source, number)
            if msg.size == 1 and msg[0] == 2:
                publish(sink, str(number), token)
                print("Mission ended after", number-2, "control ticks")
                return
            if msg.size != 3 or msg[0] not in (0, 1) or (racing and msg[0] == 0):
                raise ValueError("Expected phase, steering target and applied acceleration")
            if msg[0] == 1 and not racing:
                racing = True
                print("Verified loop. Continuing at", (number-2)*.04, flush=True)
            # Request 1 is a read-only initial observation. All later requests
            # apply an action to the observation in the previous reply.
            if number == 1:
                if racing or np.any(msg[1:]):
                    raise ValueError("Start at rest")
                samples = 1
            else:
                if not racing:
                    output = np.zeros(6)
                    if driver(2, last_scan, len(last_scan), speed, control[0], 2.6, output):
                        raise RuntimeError("Rejected observation")
                    np.testing.assert_allclose(output[:2], msg[1:], atol=1e-8, rtol=0)
                    control = output[:2].copy()
                else:
                    control = msg[1:].copy()
                samples = 4
            sensor, judge = [], []
            for _ in range(samples):
                if number > 1:
                    history = car.state.copy()
                    if lab.world.step(control[None, :])["terminated"]:
                        raise RuntimeError("INI episode timeout before mission timeout")
                state = car.state.copy()
                motor = MotorSensorSimulator.from_states(state, history, control, model, dt=.01)
                imu = IMUSimulator.from_states(state, history, .01, model)
                speed = motor["wheel_speed_rear_rad_s"]*model.wheel_radius
                sensor += [motor["wheel_speed_rear_rad_s"], imu["imu_gyro_z"], imu["imu_a_x"], imu["imu_a_y"]]
                x, y, yaw, vx = state[lab.idx]
                x -= x0 + model.lr*np.cos(yaw)
                y -= y0 + model.lr*np.sin(yaw)
                judge += [c*x+s*y, -s*x+c*y, yaw-yaw0, vx, int(car.in_collision)]
            full = np.asarray(scanner.from_env_state(0, {"car_states": [state]}), dtype=np.float64)
            ranges = np.maximum(.001, np.round(np.r_[full[::5], full[extra]], 3))
            last_scan = ranges[:216]
            publish(sink, " ".join("%.17g" % v for v in [number, *sensor, *judge, *ranges]), token)
        except Exception:
            publish(sink, f"{number} -999", token)
            raise
        number += 1


if __name__ == "__main__":
    main(Path(sys.argv[1]))
