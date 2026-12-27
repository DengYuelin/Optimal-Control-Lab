"""Fixed timing and safety audit on the actual F1Tenth-INI car."""
import math
from pathlib import Path
import sys
from time import perf_counter_ns
import numpy as np
import ocl_guard
from simulator import Lab, Course, core, SIGMA, PREVIEW, save
from teacher import DATA, train
from replay_guard import replay

# Triggered at zero-based decision indices. The synthetic gate is applied to
# the longitudinal decision problem only, never drawn into the INI map.
EVENTS = {82:"late",83:"late",101:"bad",120:"oneSweep",138:"gate"}
FIELDS = ("tick t s ey epsi v wheel sh yh ph vh dh steer acc sent brake appliedSteer "
          "appliedAcc us measured forced invalid incomplete updateNorm gate warm discard "
          "changed takeover forecast upper hPred hTrue clearance xCG yCG yaw").split()


def run(lab, course, out, name, seed, mu, policy="fixed", queued=False,
        protect=False, inject=False, enable_at=0, weights=None):
    saf = ocl_guard.Supervisor(course.table.tolist(), course.loop)
    actor = None
    if policy == "direct":
        actor = core.Actor(str(DATA/"policy/sac.txt"))
    else:
        opt = core.Options()
        ctrl = core.Controller(course.road, opt, core.Residual(), core.Memory(),
                               core.Mode.nonlinear, False, course.start, course.end)
        ctrl.prepare()
    lab.reset(course, mu)
    loc = np.random.default_rng(np.random.SeedSequence(seed).spawn(2)[0])
    prev, truth, estimate = (0., 0.), course.start, course.start
    log, ticks, status = [], 0, ""
    warm = False
    for k in range(2126):
        state = lab.car.state
        packet = np.r_[state[lab.idx], state[lab.wheel]]
        exact = course.road.project(packet, truth)
        truth = exact[0]
        view = course.road.project(packet+SIGMA*loc.standard_normal(5), estimate)
        estimate = view[0]
        if not status and truth >= course.end:
            status = "finished"
        if not status and k == 2125:
            status = "timeout"
        if status:
            # Keep the terminal measurement for independent scoring. It does
            # not have an action, timing or decision status.
            row = {f:math.nan for f in FIELDS}
            row.update(zip(FIELDS[:12],[k,.01*ticks,*exact,*view]))
            row.update(dict(clearance=saf.clearance(exact),hTrue=saf.braking(exact),
                            xCG=packet[0],yCG=packet[1],yaw=packet[2],reason="terminal"))
            if weights is not None:
                row.update(baseSteer=math.nan,baseAcc=math.nan)
            log.append(row)
            break
        event = EVENTS.get(k,"") if inject else ""
        gate = .02 if event=="gate" else -1.
        forced = event=="late"
        incomplete = False
        norm = math.nan
        enabled = protect and k>=enable_at
        if event=="bad":
            view[2] = math.nan
        pending = False
        begin = perf_counter_ns()
        if actor is not None:
            preview = [course.road.at(estimate+d)[4] for d in PREVIEW]
            requested = actor.step(*view[1:],preview)
        elif event=="oneSweep":
            # Deliberate cold solve with one update. Reject if the normalized
            # change of the sequence still exceeds the stopping tolerance.
            single = core.Options()
            single.iterations = 1
            trial,report = core.solve(course.road,single,core.Residual(),core.Memory(),
                                      view,[[0.,0.]]*single.horizon,False)
            norm = float(np.max(np.abs(np.asarray(trial)/[.45,6.])))
            incomplete = report.iterations==1 and norm>1.e-3
            requested = trial[0]
        else:
            try:
                requested, _ = ctrl.request(view)
                pending = True
            except ValueError:
                if event!="bad":
                    raise
                requested = (math.nan,math.nan)
        baseline = requested
        if weights is not None:
            preview = [course.road.at(estimate+d)[4] for d in PREVIEW]
            requested = ocl_guard.corrected(view,preview,baseline,weights)
        d = saf.decide(view,requested,0.,forced,incomplete,gate,enabled,queued)
        us = (perf_counter_ns()-begin)/1e3
        if us>40000:
            d = saf.decide(view,requested,us,forced,incomplete,gate,enabled,queued)
        # Never shift a rejected or modified sequence into the next solve.
        accept = not (d.discard or d.changed or policy=="cold" or weights is not None)
        if actor is None:
            if pending:
                ctrl.acknowledge(baseline,accept)
            else:
                ctrl.reset()
        saf.accept(d)
        applied = prev if queued else d.sent
        fields = [k,.01*ticks,*exact,*view,*requested,*d.sent,*applied,us,int(us>40000),
                  int(forced),int(event=="bad"),int(incomplete),norm,gate,int(warm and event!="oneSweep"),int(d.discard),
                  int(d.changed),int(d.emergency),d.forecast,d.upper,d.h,saf.braking(exact),
                  saf.clearance(exact),*packet[:3]]
        row = dict(zip(FIELDS,fields,strict=True))
        row["reason"]=d.status
        if weights is not None:
            row.update(baseSteer=baseline[0],baseAcc=baseline[1])
        log.append(row)
        warm = pending and accept
        prev = d.sent
        for _ in range(4):
            result = lab.world.step(np.asarray(applied)[None,:])
            ticks += 1
            if result["collisions"][0] or lab.car.in_collision:
                status = "contact"
                break
            if result["terminated"]:
                status = "terminated"
                break
    if not status or len(log)<2:
        raise RuntimeError("Missing final observation")
    result = dict(id=name,policy=policy,seed=seed,mu=mu,queued=int(queued),protect=int(protect),
                  enableAt=enable_at,status=status,seconds=log[-1]["t"],
                  finish=log[-1]["t"] if status=="finished" else math.nan,
                  stop=log[-1]["s"],steps=len(log)-1,minClearance=min(r["clearance"] for r in log),
                  minReserve=min(r["hTrue"] for r in log),
                  p95Us=np.percentile([r["us"] for r in log[:-1]],95),
                  effort=.04*sum((r["appliedSteer"]/.45)**2+(r["appliedAcc"]/6)**2 for r in log[:-1]))
    for field in ["changed","takeover","measured","forced","discard"]:
        result[field] = sum(r[field] for r in log[:-1])
    for row in log:
        for field in FIELDS:
            row[field] = format(row[field],".10g")
    save(out/(name+".csv"),log)
    print(f"{name:22s} {status:11s} {result['seconds']:.2f} s, "
          f"clearance {result['minClearance']:.3f}, reserve {result['minReserve']:.3f}, "
          f"changes {result['changed']}, takeover {result['takeover']}, "
          f"late {result['measured']}, p95 {result['p95Us']:.0f} us")
    return result


def main(out,task):
    if task not in ("all","faults","safety","hybrid","residual"):
        raise ValueError("Choose build, train, replay, faults, safety, hybrid, residual or all")
    lab = Lab()
    lap = Course(np.loadtxt(DATA/"advanced/lap.csv",delimiter=","),True)
    if task in ("all","faults"):
        section = Course(np.loadtxt(DATA/"advanced/section.csv",delimiter=","),False)
        faults = [run(lab,section,out,name,21101,.75,inject=inject)
                  for name,inject in (("clean",False),("fault",True))]
        save(out/"faults.csv",faults)
        replay(out)
    if task in ("all","safety"):
        safety = []
        for queued in (False,True):
            for enabled in (False,True):
                name=f"safe{int(queued)}{int(enabled)}"
                safety.append(run(lab,lap,out,name,21201,.44,queued=queued,protect=enabled))
        safety.append(run(lab,lap,out,"handoff",21201,.44,queued=True,protect=True,enable_at=150))
        save(out/"safety.csv",safety)
    if task in ("all","hybrid"):
        hybrid = []
        adjusted = train(lap,out)
        for policy in ("fixed","distilled","direct"):
            course = adjusted if policy=="distilled" else lap
            for enabled in (False,True):
                name=policy+str(int(enabled))
                hybrid.append(run(lab,course,out,name,21801,.60,policy=policy,protect=enabled))
        save(out/"hybrid.csv",hybrid)
    if task in ("all","residual"):
        from correction import experiment
        experiment(run,lab,lap,out)


if __name__=="__main__":
    main(Path(sys.argv[1]), sys.argv[2])
