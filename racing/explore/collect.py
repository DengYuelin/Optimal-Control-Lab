"""3.11. Run the map-free C++ driver. Only initialization and the judge use the map."""
import ctypes as ct
from pathlib import Path
import sys

import numpy as np
from simulator import Course, Lab, ROOT


def binding(path):
    step = ct.CDLL(path).explore
    array = np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags="C_CONTIGUOUS")
    step.argtypes = [ct.c_int, array, ct.c_int, ct.c_double, ct.c_double, ct.c_double, array]
    step.restype = ct.c_int
    for n, bad in [(215, 1.), (216, np.nan), (216, 0.)]:
        assert step(2, np.full(n, bad), n, 1., 0., 2., np.zeros(6)) != 0
    return step


def run(lab, course, driver, out, name, mode, cruise, duration):
    from utilities.Settings import Settings
    from utilities.car_files.vehicle_parameters import VehicleParameters
    from utilities.imu_simulator import IMUSimulator
    from utilities.motor_sensor_simulator import MotorSensorSimulator
    from utilities.lidar_simulator import LidarSimulator

    lab.reset(course, .75)
    scanner = LidarSimulator(seed=3110)
    scanner.set_map(Settings.MAP_CONFIG_FILE, ".png")
    model = VehicleParameters(Settings.ENV_CAR_PARAMETER_FILE)
    car = lab.car
    history = np.zeros_like(car.state)
    control = np.zeros(2)
    station = 0.
    observations, truth, scans, decisions = [], [], [], []
    done = False
    for j in range(round(duration*100)+1):
        state = car.state.copy()
        t = j*.01
        x, y, psi, vx = state[lab.idx]
        # Only the simulator may read hidden pose and plant states.
        motor = MotorSensorSimulator.from_states(state, history, control, model, dt=.01)
        omega = motor["wheel_speed_rear_rad_s"]
        imu = IMUSimulator.from_states(state, history, .01, model)
        truth.append([t, x-model.lr*np.cos(psi), y-model.lr*np.sin(psi), psi,
                      vx, state[lab.yidx], state[lab.wheel]])
        terminal = car.in_collision or done or j==round(duration*100)
        if j%4==0 or terminal:
            # Station is for scoring only. It does not control the recording duration.
            station, ey, *_ = course.road.project(np.r_[state[lab.idx],state[lab.wheel]], station)
            ranges = np.ascontiguousarray(scanner.from_env_state(0, {"car_states": [state]})[::5],
                                          dtype=np.float64)
            ranges = np.maximum(.001, np.round(ranges, 3))
            v = omega*model.wheel_radius
            output = np.full(6, np.nan)
            if not terminal:
                if driver(mode, ranges, len(ranges), v, control[0], cruise, output) != 0:
                    raise RuntimeError("Invalid packet")
                control = output[:2].copy()
            scans.append([t,*ranges])
            decisions.append([t,v,*output,station,ey,int(car.in_collision)])
        observations.append([t,omega,imu["imu_gyro_z"],imu["imu_a_x"],imu["imu_a_y"],
                             np.nan if terminal else control[0]])
        if terminal:
            break
        history = state
        done = bool(lab.world.step(control[None,:])["terminated"])
    a = np.array(decisions)
    crossed = np.flatnonzero(a[:,8]>=course.end)
    print(f"{name} {cruise} m/s end {t:.2f} s, station {station:.2f}, max |ey| "
          f"{abs(a[:,9]).max():.2f}, contact {bool(car.in_collision)}, done {done}, "
          f"cross {a[crossed[0],0] if len(crossed) else None}, mean speed {np.mean(a[:,1]):.2f}")
    # A truncated run cannot replace the complete aligned first-lap tape.
    if name=="explore" and (car.in_collision or j!=round(duration*100) or j%4):
        raise RuntimeError("Exploration interrupted. Keeping the previous data set.")
    out.mkdir(parents=True,exist_ok=True)
    np.savetxt(out/f"{name}.csv", a, delimiter=",", fmt="%.12g", comments="",
               header="t,v,steer,acc,wanted,sight,cap,ref,station,ey,contact")
    if name=="explore":
        for key,values,labels in [
            ("truth", truth, "t,xR,yR,psi,vx,vy,delta"),
            ("observations", observations, "t,omegaRear,gyroZ,ax,ay,deltaApplied")]:
            np.savetxt(out/f"{key}.csv",values,delimiter=",",fmt="%.12g",comments="",header=labels)
        np.savetxt(out/"ranges.csv",scans,delimiter=",",fmt="%.3f")


if __name__ == "__main__":
    agent = binding(sys.argv[1])
    dest = Path(sys.argv[2])
    vehicle = Lab()
    track = Course(np.loadtxt(ROOT/"data/RCA2/advanced/lap.csv", delimiter=","), True)
    run(vehicle, track, agent, dest, "explore", 2, 2.6, 68.)
    run(vehicle, track, agent, dest, "fixed", 1, 2.6, 68.)
    run(vehicle, track, agent, dest, "center", 0, 1.6, 68.)
    run(vehicle, track, agent, dest, "slow", 1, 1.6, 68.)
    run(vehicle, track, agent, dest, "noBearing", 3, 2.6, 68.)
