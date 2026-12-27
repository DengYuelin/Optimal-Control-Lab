"""Compare hand derivatives, CasADi AD and finite differences; verify C++ fail cases."""
from pathlib import Path
import csv
import sys
import numpy as np
import ocl_solvers as cpp
from generate import model, H

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(sys.argv[1])
ROAD = np.loadtxt(ROOT/"data/RCA2/advanced/section.csv",delimiter=",").tolist()


def hand(x,u,k):
    """Away from switching surfaces, columns refer to [x; u]."""
    I = np.eye(7)
    wheel, dw = x[4], I[4]
    avg, da = 0., 0.
    for _ in range(4):
        avg += .25*wheel
        da = da+.25*dw
        diff = .2121*(u[0]-wheel)
        if abs(diff)<.032:
            dw = dw+.2121*(I[5]-dw)
        wheel += np.clip(diff,-.032,.032)
    v = max(0,x[3]+.02*u[1])
    dv = (I[3]+.02*I[6])*(v>0)
    b = max(.35,1-k*x[1])
    db = -k*I[1]*(b>.35)
    ds = v*np.cos(x[2])/b
    dds = (dv*np.cos(x[2])-I[2]*v*np.sin(x[2])-ds*db)/b
    yaw = v*np.tan(avg)/.256
    dyaw = (np.tan(avg)*dv+v*da/np.cos(avg)**2)/.256
    ddrag = .11*np.sign(v*yaw)*(yaw*dv+v*dyaw)
    alive = x[3]+.04*(u[1]-.15-.11*abs(v*yaw))>0
    return np.stack([I[0]+.04*dds, I[1]+.04*(dv*np.sin(x[2])+I[2]*v*np.cos(x[2])),
                     I[2]+.04*(dyaw-k*dds),(I[3]+.04*(I[6]-ddrag))*alive,dw])


if __name__ == "__main__":
    rng = np.random.default_rng(29)
    _, ad = model()
    rows = []
    for i in range(128):
        z = rng.uniform([25,-.09,-.2,1,-.25,-.4,-5],[43,.09,.2,3.7,.25,.4,5])
        x,u,k = z[:5],z[5:],rng.uniform(-1,1)
        y,A = cpp.step(x,u,k)
        y0,J = ad(x,u,k)
        A = np.asarray(A).reshape(5,7,order="F")
        def f(w):
            return np.asarray(cpp.original(w[:5],w[5:],k))
        h = 1e-6
        fd = np.stack([(f(z+h*e)-f(z-h*e))/(2*h) for e in np.eye(7)],axis=1)
        rows.append([i,np.max(abs(f(z)-y)),np.max(abs(hand(x,u,k)-A)),np.max(abs(fd-A)),
                     np.max(abs(np.asarray(J)-A)),*x,*u,k,*A.ravel()])
    worst = np.max(rows,axis=0)[1:5]
    print("Original vs C, hand vs AD, finite differences vs AD, CasADi vs C:", worst)
    assert max(worst)<1e-7
    with (OUT/"derivatives.csv").open("w",newline="") as out:
        writer=csv.writer(out,lineterminator="\n")
        writer.writerow(["sample","model","hand","difference","generated","s","ey","epsi","v","wheel",
                         "steer","acc","curvature"]+[f"J{i+1}{j+1}" for i in range(5) for j in range(7)])
        writer.writerows(rows)
    bad = [29.25,.099,.3,3,.04]
    d = cpp.Driver(ROAD,"sqp",.10,1)
    d.prepare(bad,np.zeros((H,2)))
    req,_,status,calls,_,_,reject,_ = d.command(bad,0)
    assert status=="first_gate_unreachable" and reject and calls==0 and req[1]<0
    try:
        d.prepare(bad,np.zeros((H,2)))
        d.command([np.nan]*5,0)
        raise AssertionError("NaN accepted")
    except ValueError:
        pass
    for mode in ("sqp","soft","rti","mppi"):
        x = [29.25,.04,-.035,2.7,.065]
        d = cpp.Driver(ROAD,mode,.20,256)
        warm = np.zeros((H,2))
        if mode=="mppi":
            warm[:,0] = np.interp(x[0]+np.arange(H)*.108,np.asarray(ROAD)[:,0],np.asarray(ROAD)[:,10])
        d.prepare(x,warm)
        r = d.command(x,29)
        print(mode, r[0], r[2:])
        assert not r[6] and np.all(np.isfinite(r[1])) and r[4]<1e-5
        if mode=="rti": assert r[3]==1
