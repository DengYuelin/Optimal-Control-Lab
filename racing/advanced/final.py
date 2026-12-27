"""Blind road test. The simulator alone receives the test friction."""
from pathlib import Path
from time import perf_counter
import subprocess
import numpy as np
import ocl_race as core
from simulator import ROOT,save
from learning import fit,terminal

POLICY=ROOT/"data/RCA2/policy/sac.txt"
ACTOR=ROOT/"racing/lesson215/run.sh"
BUDGET=1100


def verify_policy(model):
    subprocess.run(["bash",str(ACTOR),"verify","--folder",str(Path(model).parent)],
                   cwd=ROOT,check=True)


def sac_runs(b):
    verify_policy(POLICY)
    scores=[]
    for mu in (.75,.60):
        for seed in (1501,1502):
            key=f"sac_{round(100*mu)}_{seed}"
            trial=b.lab.run(key,"sac",b.lap,seed=seed,actor=POLICY,mu=mu)
            trial.write(b.folder)
            trial.actor_data(b.lap,b.folder/(key+"_inputs.csv"))
            scores.append(trial.info)
            save(b.folder/"sac.csv",scores)


def initial_models(folder,length):
    gp=core.Residual()
    gp.basis=np.loadtxt(folder/"basis.csv",delimiter=",").tolist()
    gp.inv=np.loadtxt(folder/"inverse.csv",delimiter=",").tolist()
    m=core.Memory()
    m.length=length
    m.points=np.loadtxt(folder/"memory.csv",delimiter=",").tolist()
    gp.validate()
    m.validate()
    return gp,m


def blind(b,road_case):
    # One independent evaluation per surface. The post-practice score uses
    # the identical held-out noise tape, never a practice trajectory.
    mu,seed={1:(.53,1601),2:(.48,1602)}[road_case]
    gp,memory=initial_models(b.folder,b.lap.end)
    verify_policy(POLICY)
    prefix=f"blind{road_case}"
    fixed={"ilqg":dict(mode="offline",noise=.18,iterations=4),
           "gpilqg":dict(mode="offline",noise=.18,iterations=4,gp=gp),
           "mpc":dict(noise=.18,iterations=4),"gpmpc":dict(noise=.18,iterations=4,gp=gp)}
    free={name:dict(contour=True,free=True,**options) for name,options in
          dict(mpcc={},gprace=dict(gp=gp),lmpc=dict(memory=memory),
               fusion=dict(gp=gp,memory=memory)).items()}
    free["sac"]=dict(actor=POLICY)
    scores=[]
    practice=[]
    for name,config in (fixed|free).items():
        key=f"{prefix}_{name}"
        group="path" if name in fixed else "race"
        def evaluate(stage,settings,spent,seconds,updated):
            t=b.lab.run(key+"_"+stage,name,b.lap,seed=seed,mu=mu,**settings)
            t.write(b.folder)
            scores.append(t.info|dict(group=group,stage=stage,practice=spent,
                                       updateSec=seconds,update=updated))
            save(b.folder/(prefix+".csv"),scores)
        evaluate("first",config,0,0,"frozen")
        # No training on first/post evaluation records. Each method collects
        # the same number of NEW state-action transitions, including failures.
        spent=0
        episodes=[]
        paths=[]
        while spent<BUDGET:
            k=len(episodes)
            runid=f"{key}_practice{k}"
            t=b.lab.run(runid,name,b.lap,seed=seed*100+k,mu=mu,budget=BUDGET-spent,**config)
            spent+=t.info["steps"]
            if t.info["steps"]<1 or spent>BUDGET:
                raise RuntimeError("Bad practice accounting")
            episodes.append(t)
            t.write(b.folder)
            practice.append(t.info)
            save(b.folder/(prefix+"_practice.csv"),practice)
            if name=="sac":
                path=b.folder/(runid+"_inputs.csv")
                t.actor_data(b.lap,path)
                paths.append(path)
        changed=config.copy()
        updates=[]
        clock=perf_counter()
        if "gp" in config:
            changed["gp"]=fit(b.lap,episodes)
            updates.append("gp")
        if "memory" in config:
            successful=[t for t in episodes if t.info["status"]=="finished"]
            if successful:
                changed["memory"]=terminal(b.lap,min(successful,key=lambda t:t.info["valid"]))
                updates.append("history")
            else:
                # Do not retain a previous-surface terminal condition after a failed recheck.
                changed.pop("memory")
                updates.append("reject_history")
        if name=="sac":
            dst=b.folder/(prefix+"_actor")
            cmd=["bash",str(ACTOR),"adapt","--out",str(dst)]
            for path in paths:
                cmd.extend(["--input",str(path)])
            subprocess.run(cmd,cwd=ROOT,check=True)
            changed["actor"]=dst/"sac.txt"
            updates.append("sac")
        elapsed=perf_counter()-clock
        if name=="sac":
            verify_policy(changed["actor"])
        evaluate("post",changed,spent,elapsed,"+".join(updates) or "frozen")
