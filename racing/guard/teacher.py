"""Distil a frozen SAC actor into a map-conditioned speed reference."""
from pathlib import Path
import sys
import numpy as np
import ocl_guard
from simulator import Course, ROOT, PREVIEW, core

DATA = ROOT / "data/RCA2"
WEIGHTS = DATA / "guard/speed.csv"


def speed_course(course, weights=None):
    """Swap only reference speed, then construct exactly the same MPC."""
    if weights is None:
        weights = np.loadtxt(WEIGHTS, delimiter=",")
    table = np.asarray(ocl_guard.speed_table(course.table.tolist(), weights.tolist()))
    np.testing.assert_array_equal(np.delete(table, 9, axis=1), np.delete(course.table, 9, axis=1))
    return Course(table, True)


def train(course, out):
    """Choose the closest equilibrium on a fixed grid at each map station."""
    actor = core.Actor(str(DATA / "policy/sac.txt"))
    speeds = np.linspace(1.15, 3.6, 50)
    features, labels = [], []
    for row in course.table[:-1]:
        k = np.array([course.road.at(row[0]+d)[4] for d in PREVIEW])
        features.append([1., *abs(k), *(k*k)])
        # Evaluate the teacher on the centreline at a steering angle compatible
        # with its local curvature, using the same drag model as the controller.
        wheel = np.arctan(.256*k[0])
        offered = np.array([actor.step(0., 0., v, wheel, k.tolist())[1] for v in speeds])
        drag = .15 + .11*speeds**2*abs(k[0])
        labels.append(speeds[np.argmin(abs(offered-drag))])
    X = np.asarray(features)
    y = np.asarray(labels)
    weights = np.linalg.solve(X.T@X + .1*np.diag([0.]+[1.]*12), X.T@y)
    np.savetxt(out/"speed.csv", weights[None, :], delimiter=",", fmt="%.17g")
    result = speed_course(course, weights)
    speed = result.table[:-1,9]
    np.testing.assert_allclose(speed, np.clip(X@weights,1.15,3.6), atol=1e-12, rtol=0)
    values = np.c_[course.table[:-1,0],y,course.table[:-1,9],speed]
    np.savetxt(out/"targets.csv", values, delimiter=",", header="s,teacher,fixed,distilled",
               comments="", fmt="%.10g")
    print(f"{len(y)} stations, speed range {speed.min():.3f}..{speed.max():.3f} m/s, "
          f"in-sample RMSE {np.sqrt(np.mean((speed-y)**2)):.5f} m/s")
    return result


if __name__ == "__main__":
    train(Course(np.loadtxt(DATA/"advanced/lap.csv", delimiter=","), True), Path(sys.argv[1]))
