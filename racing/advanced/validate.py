"""Replay the MATLAB finite-horizon problems before evaluating INI."""
import numpy as np
import ocl_race as core
from simulator import save


def verify(folder):
    r=core.Route(np.loadtxt(folder/"section.csv",delimiter=",").tolist(),False)
    report=[]
    for mode in ("ilqr","ilqg","linear","mpcc","gp","memory","fusion"):
        opt=core.Options()
        opt.iterations=2
        opt.noise=.32 if mode=="ilqg" else 0.
        opt.contour=opt.free_line=mode in ("mpcc","memory","fusion")
        gp=core.Residual()
        mem=core.Memory()
        if mode in ("gp","fusion"):
            gp.basis=[[2,.25,0,-.2,.15],[2,.55,.4,.1,-.13]]
            gp.inv=[[.4,0],[0,.4]]
            opt.robust=True
        if mode in ("memory","fusion"):
            mem.length=r.length
            mem.points=[[0,0,0,3,0,8],[7,0,0,3,0,5],[12,.05,0,2.7,.03,4],[24,0,0,3,0,0]]
        result,stats=core.solve(r,opt,gp,mem,[29.25,.04,-.035,2.7,.065],[[0.,0.]]*15,mode=="linear")
        goal=np.loadtxt(folder/f"reference-{mode}.csv",delimiter=",")
        err=np.max(np.abs(goal-result))
        print(f"MATLAB replay {mode}: max difference {err:.3g}")
        np.testing.assert_allclose(result,goal,rtol=0,atol=1e-6)
        report.append(dict(mode=mode,maxAbs=err,before=stats.before,after=stats.after))
    save(folder/"parity.csv",report)
