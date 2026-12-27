"""Learn from estimated states, applied commands and lap completion events only."""
import numpy as np
from scipy.ndimage import gaussian_filter1d
import ocl_race as core
from simulator import DT


def samples(course,trial):
    a = trial.log
    x = np.column_stack((a.sh,a.yh,a.ph,a.vh,a.dh))
    action = np.column_stack((a.sent,a.brake))
    model = core.Residual()
    pred = np.asarray([core.dynamics(z,u,course.road.at(z[0]),model)
                       for z,u in zip(x[:-1],action[:-1])])
    delta = (x[1:,2:4]-pred[:,2:4])/DT
    # A speed/heading finite difference amplifies measurement jitter. Average
    # transitions within this completed training episode, never across splits.
    regular = (np.diff(a.t)>.039)&(a.late[:-1]==0)
    if trial.info["status"] in ("contact","terminated"):
        regular[-1]=False
    smooth=np.zeros_like(delta)
    edges=np.flatnonzero(np.diff(np.r_[False,regular,False]))
    for start,stop in zip(edges[::2],edges[1::2]):
        smooth[start:stop]=gaussian_filter1d(delta[start:stop],1.5,axis=0)
    valid = (x[:-1,3]>.9)&regular
    F = np.column_stack((x[:-1,3]/1.3,x[:-1,4]/.18,action[:-1,1]/3))
    return F[valid],smooth[valid],delta[valid]


def fit(course,episodes,n=18):
    groups=[samples(course,t) for t in episodes]
    F,Y,_=(np.vstack(a) for a in zip(*groups))
    if len(F)<n:
        raise ValueError("Not enough reliable transitions")
    # Deterministic farthest-first centres. Fit an exact two-output GP to
    # local averages rather than treating 1000 correlated ticks as independent.
    idx=[np.argmin(np.sum((F-F.mean(0))**2,axis=1))]
    dist=np.full(len(F),np.inf)
    for _ in range(n-1):
        dist=np.minimum(dist,np.sum((F-F[idx[-1]])**2,axis=1))
        idx.append(np.argmax(dist))
    bins=np.argmin(np.sum((F[:,None,:]-F[idx])**2,axis=2),axis=1)
    X=np.array([F[bins==j].mean(0) for j in range(n)])
    vals=np.array([Y[bins==j].mean(0) for j in range(n)])
    count=np.bincount(bins)
    K=np.exp(-.5*np.sum((X[:,None,:]-X)**2,axis=2))
    inv=np.linalg.solve(K+np.diag(.04+1./count),np.eye(n))
    gp=core.Residual()
    gp.basis=np.column_stack((X,inv@vals)).tolist()
    gp.inv=inv.tolist()
    gp.validate()
    return gp


def predict_check(course,gp,trial):
    # Re-evaluate the full one-step predictor: the corrected yaw rate
    # also changes cornering resistance in the speed equation.
    a=trial.log
    x=np.column_stack((a.sh,a.yh,a.ph,a.vh,a.dh))
    u=np.column_stack((a.sent,a.brake))
    idx=np.flatnonzero((a.vh[:-1]>.9)&(np.diff(a.t)>.039)&(a.late[:-1]==0))
    def evaluate(model):
        pred=np.array([core.dynamics(x[i],u[i],course.road.at(a.sh[i]),model) for i in idx])
        return np.sqrt(np.mean(((x[idx+1,2:4]-pred[:,2:4])/DT)**2,axis=0))
    base,updated=evaluate(core.Residual()),evaluate(gp)
    return dict(heldout=trial.info["id"],samples=len(idx),yawBase=base[0],yawGP=updated[0],
                accelBase=base[1],accelGP=updated[1])


def terminal(course,trial):
    if trial.info["status"]!="finished" or not course.loop:
        raise ValueError("Only a verified complete lap can supply cost-to-go")
    a=trial.log
    # Remove backward jumps due to localization noise; remaining cost is the
    # observed time to the actual finish, not the distance on the centreline.
    keep=np.r_[True,a.sh[1:]>np.maximum.accumulate(a.sh[:-1])]
    z=np.column_stack((a.yh,a.ph,a.vh,a.dh,a.t[-1]-a.t))
    grid=np.linspace(0.,course.end,int(np.ceil(course.end/.2))+1)
    points=np.column_stack((grid,*[np.interp(grid,a.sh[keep],v[keep]) for v in z.T]))
    points[0,-1],points[-1,-1]=a.t[-1],0.
    m=core.Memory()
    m.length=course.end
    m.points=points.tolist()
    m.validate()
    return m


def learning_runs(b):
    from simulator import save
    folder=b.folder
    attempts=[]
    def collect(tag,seed):
        t=b.lab.run("history_"+tag,tag,b.lap,seed=seed)
        t.write(folder)
        attempts.append(t.info)
        return t
    train=collect("source",1201)
    valid=collect("validation",1202)
    save(folder/"history.csv",attempts)
    gp=fit(b.lap,[train])
    memory=terminal(b.lap,train)
    save(folder/"prediction.csv",[predict_check(b.lap,gp,valid)])
    for field,data in (("basis",gp.basis),("inverse",gp.inv),("memory",memory.points)):
        np.savetxt(folder/(field+".csv"),data,delimiter=",",fmt="%.14g")
    # All four use identical input noise assumptions, the fifth widens the margin.
    b.batch("gpfeedback",b.section,{"ilqg":dict(mode="offline"),
        "gpilqg":dict(mode="offline",gp=gp),"mpc":{},"gpmpc":dict(gp=gp),
        "margin":dict(gp=gp,robust=True)},[1211,1212],noise=.18,disturbance=.18,iterations=4)
    # Cross the two independent choices on one circuit. Each learner
    # receives just its own new experience after the first race.
    results=[]
    for name in ("base","gp","lmpc","fusion"):
        use_gp=name in ("gp","fusion")
        use_mem=name in ("lmpc","fusion")
        chosen=train
        local_gp=gp if use_gp else None
        local_mem=memory if use_mem else None
        for j in range(3):
            key=f"learn_{name}_{j}"
            trial=b.lab.run(key,name,b.lap,seed=1310+j,contour=True,free=True,
                            gp=local_gp,memory=local_mem)
            trial.write(folder)
            results.append(trial.info|dict(round=j,history=chosen.info["id"] if use_mem else "none"))
            save(folder/"learn.csv",results)
            if trial.info["status"]=="finished" and j<2:
                if use_gp:
                    local_gp=fit(b.lap,[train,trial])
                if use_mem and trial.info["valid"]<chosen.info["valid"]:
                    chosen=trial
                    local_mem=terminal(b.lap,chosen)
