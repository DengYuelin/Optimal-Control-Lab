"""Paired 40 ms experiments; C++ owns controller decisions, Python owns INI."""
from pathlib import Path
from time import perf_counter_ns
import sys
import numpy as np
from simulator import Lab, Course, SIGMA, save, ROOT
from generate import H, BOUND
from replay import Replay
import ocl_solvers as cpp

OUT = Path(sys.argv[1])
ROAD = np.loadtxt(ROOT/"data/RCA2/advanced/section.csv",delimiter=",")
STEPS = 420
BUDGET = 40000.


def initial(s,v):
    k = s+np.arange(H)*.04*max(v,1.)
    return np.column_stack([np.interp(k,ROAD[:,0],ROAD[:,10]), np.full(H,.25)])


def run(world,course,mode,n,seed,width):
    name = f"{mode}{n}_{seed}"
    driver = cpp.Driver(ROAD.tolist(),mode,width,max(1,n))
    world.reset(course,.75)
    random_obs,random_act = [np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(2)]
    obs = random_obs.standard_normal((STEPS+1,5))*SIGMA
    act = random_act.standard_normal((STEPS,2))*.32
    guess = [course.start,0.,0.,0.,0.]
    warm = initial(course.start,0.)
    truth = estimate = course.start
    previous = (0.,0.)
    status = ""
    ticks = 0
    records = []
    packets = []
    for i in range(STEPS+1):
        state = world.car.state
        if not np.isfinite(state).all():
            raise ValueError("Invalid physical state")
        packet = np.r_[state[world.idx],state[world.wheel]]
        exact = course.road.project(packet,truth)
        truth = exact[0]
        if not status and (truth>=course.end or i==STEPS):
            status = "finished" if truth>=course.end else "timeout"
        if not status:
            start = perf_counter_ns()
            driver.prepare(guess,warm)
            prep = (perf_counter_ns()-start)/1e3
        # The packet becomes available only after preparation.
        view = course.road.project(packet+obs[i],estimate)
        estimate = view[0]
        if not status:
            start = perf_counter_ns()
            req,plan,exitcode,calls,kkt,violation,reject,cost = driver.command(view,seed*10000+i)
            feedback = (perf_counter_ns()-start)/1e3
            late = prep+feedback>BUDGET
            sent = previous if late else req
            if mode=="rti":
                packets.append((guess,view,warm,np.asarray(driver.preview),req,exitcode))
            guess = cpp.step(view,sent,course.road.at(estimate)[4])[0]
            warm = initial(estimate,view[3]) if (reject or late) else np.asarray(plan[1:]+plan[-1:])
            previous = sent
        else:
            prep=feedback=calls=kkt=violation=reject=late=cost=0
            req=sent=(0.,0.)
            exitcode="terminal"
        records.append((.01*ticks,*exact,*packet[:3],*view,*req,*sent,prep,feedback,prep+feedback,
                        int(late),calls,kkt,violation,int(reject),cost,exitcode))
        if status:
            break
        applied = np.clip(np.asarray(sent)*(1+act[i]),*BOUND)
        for _ in range(4):
            result = world.world.step(applied[None,:])
            ticks+=1
            if result["collisions"][0] or world.car.in_collision:
                status="contact"
                break
            if result["terminated"]:
                status="terminated"
                break
    header = ("t s ey epsi v wheel xCG yCG yaw sh yh ph vh dh steer acc sent brake "
              "prep feedback total late calls kkt violation rejected cost exitcode").split()
    rows = [dict(zip(header,a)) for a in records]
    a = np.rec.fromrecords(records,names=header)
    b = a[:-1]
    completed = status=="finished"
    rms = float("nan")
    if completed:
        if max(np.diff(a.s))>.6: raise RuntimeError("Projection discontinuity")
        keep = np.r_[True,a.s[1:]>np.maximum.accumulate(a.s[:-1])]
        rms = 100*np.sqrt(np.mean(np.interp(np.linspace(28,44,161),a.s[keep],a.ey[keep])**2))
    result = dict(id=name,mode=mode,samples=n,seed=seed,width=width,status=status,
                  contact=int(status=="contact"),steps=len(b),seconds=a.t[-1],rmsCm=rms,
                  actual=max(0.,max(abs(a.ey))-width),predicted=max(b.violation),
                  acceptedGap=max(b.violation[(b.rejected==0)&(b.late==0)],default=0.),
                  rejects=sum(b.rejected),late=sum(b.late),latePct=100*np.mean(b.late),
                  meanCalls=b.calls.mean(),meanPrep=b.prep.mean(),meanFeedback=b.feedback.mean(),
                  meanTotal=b.total.mean(),p95=np.percentile(b.total,95),p99=np.percentile(b.total,99),
                  worst=max(b.total),stationary=sum(b.exitcode=="stationary"),
                  qpRejected=sum(b.exitcode=="qp_rejected"),unreachable=sum(b.exitcode=="first_gate_unreachable"))
    # Archive all local measurements. The repository keeps one seed in detail.
    save(OUT/(name+".csv"),rows)
    print(f"{name:19} {status:10} rms {rms:.2f}cm actual {result['actual']:.3g}m predicted {result['predicted']:.3g}m "
          f"rejected {result['rejects']} p95 {result['p95']:.0f}us late {result['late']}")
    return result,packets


def replay(episodes):
    oracle = Replay()
    records=[]
    for seed,width,packets in episodes:
        for i,(prior,x,warm,road,sent,code) in enumerate(packets):
            action=oracle(prior,x,warm,road,width)
            records.append(dict(seed=seed,tick=i,status=code,refSteer=action[0],cppSteer=sent[0],
                                refAcc=action[1],cppAcc=sent[1],error=max(abs(action-sent))))
    worst=max(r["error"] for r in records)
    print("Per-tick RTI check",len(records),worst)
    save(OUT/"packets.csv",records)
    assert worst<1e-7


def probes():
    rows=[]
    for scenario,x in [("approach",[30.,.04,.14,3.,.25]),("outside",[29.25,.099,.3,3.,.04])]:
        for mode in ["soft","sqp"]:
            d=cpp.Driver(ROAD.tolist(),mode,.1,1)
            d.prepare(x,initial(x[0],x[3]))
            req,plan,reason,calls,_,gap,reject,_=d.command(x,0)
            y=x
            for i,(u,r) in enumerate(zip(plan,d.preview)):
                y=cpp.step(y,u,r[4])[0]
                rows.append(dict(scenario=scenario,mode=mode,step=i+1,y=y[1],steer=req[0],acc=req[1],
                                 violation=gap,rejected=int(reject),exitcode=reason,calls=calls))
            print(scenario,mode,reason,req,gap)
    save(OUT/"gates.csv",rows)


if __name__=="__main__":
    probes()
    world = Lab()
    course = Course(ROAD,False)
    report,episodes=[],[]
    for mode,n,seed,width in [("soft",0,2801,.085),("sqp",0,2801,.085)] + [
        (mode,n,seed,.24) for seed in (2901,2902,2903)
        for mode,n in [("sqp",0),("rti",0),("mppi",64),("mppi",256),("mppi",1024)]]:
        info,packets=run(world,course,mode,n,seed,width)
        report.append(info)
        if packets: episodes.append((seed,width,packets))
        if sys.argv[2]=="quick" and len(report)==7: break
    save(OUT/"summary.csv",report)
    replay(episodes)
