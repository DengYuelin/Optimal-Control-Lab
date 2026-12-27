"""Optional 2.18 experiment: supervised action residual on one development lap."""
import numpy as np
import ocl_guard
from simulator import PREVIEW, core, save
from teacher import DATA


def experiment(run, lab, course, out):
    # Reset warm starts in the baseline, fit lap and both evaluation runs.
    # This avoids shifting a plan when a different action was actually used.
    dev = run(lab, course, out, "deltaTrain", 21802, .75, policy="cold")
    if dev["status"] != "finished" or dev["discard"]:
        raise RuntimeError("Need one complete development lap without missed actions")
    a = np.genfromtxt(out/"deltaTrain.csv", names=True, delimiter=",")[:-1]
    k = np.array([[course.road.at(s+d)[4] for d in PREVIEW] for s in a["sh"]])
    state = np.column_stack([a[key] for key in ("sh","yh","ph","vh","dh")])
    actor = core.Actor(str(DATA/"policy/sac.txt"))
    target = np.array([actor.step(*x[1:],p.tolist()) for x,p in zip(state,k)])
    target = np.clip(target, [-.466,-6.], [.434,6.])
    base = np.column_stack([a["steer"], a["acc"]])
    phi = np.column_stack([np.ones(len(a)),state[:,1:]/[.15,.2,3.5,.45],k,base/[.45,6.]])
    y = target-base
    reg = np.diag([0.]+[1.]*12)
    w = np.linalg.solve(phi.T@phi+reg,phi.T@y)
    weights = w.T.tolist()
    prediction = np.clip(base+np.clip(phi@w,[-.04,-.8],[.04,.8]),[-.466,-6.],[.434,6.])
    cpp = [ocl_guard.corrected(x.tolist(),p.tolist(),u.tolist(),weights)
           for x,p,u in zip(state,k,base)]
    np.testing.assert_allclose(prediction,cpp,rtol=0,atol=1.e-12)
    np.savetxt(out/"deltaWeights.csv",w,delimiter=",",fmt="%.17g")
    np.savetxt(out/"deltaTeacher.csv",target,delimiter=",",fmt="%.17g")
    save(out/"deltaFit.csv",[dev])
    rows = []
    for policy in ("cold","residual"):
        for enabled in (False,True):
            rows.append(run(lab,course,out,policy+str(int(enabled)),21801,.60,policy,
                            protect=enabled,weights=weights if policy=="residual" else None))
    save(out/"delta.csv",rows)
