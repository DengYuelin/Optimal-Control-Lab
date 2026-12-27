"""Generate plain C from the CasADi discrete model, Jacobian and dense QP."""
import casadi as cs
import numpy as np

H = 16
Q = np.array([0., 324., 16., 2.25, .36])
R = np.array([1., .055])
BOUND = np.array([-.466, -6.]), np.array([.434, 6.])


def model():
    x = cs.SX.sym("x", 5)
    u = cs.SX.sym("u", 2)
    k = cs.SX.sym("curvature")
    wheel, avg = x[4], 0.
    for _ in range(4):
        avg += .25*wheel
        wheel += cs.fmin(.032, cs.fmax(-.032, .2121*(u[0]-wheel)))
    v = cs.fmax(0., x[3]+.02*u[1])
    ds = v*cs.cos(x[2])/cs.fmax(.35, 1-k*x[1])
    yaw = v*cs.tan(avg)/.256
    vdot = u[1]-.15-.11*cs.fabs(v*yaw)
    y = cs.vertcat(x[0]+.04*ds, x[1]+.04*v*cs.sin(x[2]), x[2]+.04*(yaw-k*ds),
                   cs.fmax(0., x[3]+.04*vdot), wheel)
    J = cs.densify(cs.jacobian(y, cs.vertcat(x, u)))
    return cs.Function("transition", [x, u, k], [y]), cs.Function("sensitivity", [x, u, k], [y, J])


def qp():
    n = 2*H
    solver = cs.conic("active", "qrqp", {"h": cs.Sparsity.dense(n,n), "a": cs.Sparsity.dense(H,n)},
                      {"print_header": False, "print_info": False, "print_iter": False,
                       "max_iter": 80, "error_on_fail": False})
    p = [cs.MX.sym("h", n, n), cs.MX.sym("g", n), cs.MX.sym("a", H, n),
         cs.MX.sym("lba", H), cs.MX.sym("uba", H), cs.MX.sym("lbx", n), cs.MX.sym("ubx", n)]
    w = solver(**dict(zip(("h","g","a","lba","uba","lbx","ubx"),p)))
    return cs.Function("direction", p, [w["x"],w["lam_x"],w["lam_a"]])


if __name__ == "__main__":
    code = cs.CodeGenerator("vehicle.c", {"with_header": True})
    for func in (*model(), qp()):
        code.add(func)
    code.generate()
    print("CasADi", cs.__version__, "horizon", H)
