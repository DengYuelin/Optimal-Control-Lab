"""F1Tenth-INI lab: keep the hidden car, the localization packet and scoring separate."""
from dataclasses import dataclass
from pathlib import Path
from time import perf_counter_ns
import csv
import math
import numpy as np
import ocl_race as core
# make_world only imports the upstream simulator after setting its test configuration.
import ocl_pid21
from experiment import make_world

ROOT = Path(__file__).resolve().parents[2]
SIGMA = np.array([.020,.020,.010,.030,.005])
DT = .04
PREVIEW = (0.,.3,.6,1.,1.6,2.4)
# t in seconds. Truth and estimates are separate: [s, ey, epsi, vx, wheel]
# vs [sh, yh, ph, vh, dh]. Both acc and brake are signed accelerations.
COLUMNS = ('t s ey epsi v wheel sh yh ph vh dh steer acc sent brake us late iterations '
           'accepted violation slip yref vref yawRate vy xCG yCG yaw').split()


def save(path, records):
    if not records:
        raise ValueError("No trials")
    with path.open("w",newline="") as f:
        writer = csv.DictWriter(f,fieldnames=list(records[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def lap_table(folder, mu, cap=3.4, use=.76, centre=False):
    geom = np.loadtxt(folder/"map.csv",delimiter=",")
    design = np.array(core.plan_lap(geom,mu,cap,use))
    xy = geom[:,:2]
    def tangent(z):
        chord = np.roll(z,-1,0)-np.roll(z,1,0)
        return np.arctan2(chord[:,1],chord[:,0])
    yaw = tangent(xy)
    ds = np.linalg.norm(np.roll(xy,-1,0)-xy,axis=1)
    turn = np.roll(yaw,-1)-np.roll(yaw,1)
    k = np.arctan2(np.sin(turn),np.cos(turn))/(ds+np.roll(ds,1))
    if centre:
        design[:,0] = 0
        design[:,2] = k
    path = xy+design[:,0,None]*np.column_stack((-np.sin(yaw),np.cos(yaw)))
    h = tangent(path)-yaw
    ref = np.column_stack((xy,yaw,k,geom[:,2:],design[:,0],np.arctan2(np.sin(h),np.cos(h)),
                           design[:,1],np.arctan(.256*design[:,2])))
    return np.column_stack((np.r_[0,ds.cumsum()],np.vstack((ref,ref[0]))))


@dataclass
class Course:
    table: np.ndarray
    loop: bool
    def __post_init__(self):
        self.road = core.Route(self.table.tolist(),self.loop)
        self.start,self.end = (0.,self.road.length) if self.loop else (24.,44.)


@dataclass
class Trial:
    info: dict
    log: np.recarray
    # The terminal row contains a final observation and no decision.
    def write(self, folder):
        np.savetxt(folder/(self.info['id']+".csv"),
                   np.column_stack([self.log[n] for n in COLUMNS]),delimiter=",",
                   header=",".join(COLUMNS),comments="",fmt="%.10g")

    def actor_data(self, course, filename):
        a = self.log
        curves = [[course.road.at(s+h)[4] for h in PREVIEW] for s in a.sh]
        done = np.zeros(len(a))
        done[-2] = int(self.info["status"] in ("contact","outside"))
        # Training transitions are derived from estimated progress.
        data = np.column_stack((a.sh,a.yh,a.ph,a.vh,a.dh,curves,a.sent,a.brake,
                                np.r_[np.diff(a.sh),0.],done))
        np.savetxt(filename,data,delimiter=",",fmt="%.10g",comments="",
                   header="s,ey,epsi,vx,wheel,k0,k1,k2,k3,k4,k5,steer,accel,ds,done")


def evaluate(name,tag,course,log,status,seed,mu,nominal,prep,mode,stale):
    a = log
    r = a[:-1]
    # Score on a common station grid, with only first forward crossings.
    done = status=="finished"
    rms = peak = exit_speed = speed_rms = float('nan')
    if done:
        first = np.r_[True,a.s[1:]>np.maximum.accumulate(a.s[:-1])]
        grid = np.linspace(course.start if course.loop else 28,course.end,
                           round((course.end-(course.start if course.loop else 28))/.1)+1)
        e = np.interp(grid,a.s[first],(a.ey-a.yref)[first])
        rms,peak = np.sqrt(np.mean(e**2))*100,np.max(np.abs(e))*100
        speed_rms = np.sqrt(np.mean(np.interp(grid,a.s[first],(a.v-a.vref)[first])**2))
        exit_speed = np.interp(44 if not course.loop else course.end,a.s[first],a.v[first])
    return dict(id=name,mode=tag,seed=seed,mu=mu,nominal=nominal,status=status,
                seconds=a.t[-1],valid=a.t[-1] if done else float('nan'),stop=a.s[-1],
                rmsCm=rms,peakCm=peak,speedRms=speed_rms,exitSpeed=exit_speed,steps=len(r),
                ticksLate=int(r.late.sum()),forced=stale,meanUs=r.us.mean(),p95Us=np.percentile(r.us,95),
                maxUs=r.us.max(),setupMs=prep,iterations=r.iterations.mean(),accepted=r.accepted.mean(),
                maxSlack=r.violation.max(),maxSlip=np.max(abs(a.slip)),
                slidingS=DT*np.sum((abs(r.slip)>.18)&(r.v>1)),solver=mode)


class Lab:
    def __init__(self):
        cfg = dict(dt=.01,Ts=.04,steer=[-.466,.434],lr=.12137,x0=[0.,0.,0.,0.])
        self.world,self.initial,self.idx,self.wheel = make_world(cfg)
        self.car = self.world.agents[0]
        from utilities.state_utilities import ANGULAR_VEL_Z_IDX, LINEAR_VEL_Y_IDX
        self.ridx,self.yidx = ANGULAR_VEL_Z_IDX,LINEAR_VEL_Y_IDX

    def reset(self,course,mu):
        import jax.numpy as jnp
        r = course.road.at(course.start)
        x,y,yaw = r[1:4]
        initial = self.initial.copy()
        initial[0,self.idx] = [x+.12137*math.cos(yaw),y+.12137*math.sin(yaw),yaw,0.]
        self.world.reset(initial_states=initial)
        self.world.check_map_collision()
        if self.car.in_collision:
            raise RuntimeError("Occupied starting grid")
        # Both the host and the compiled JAX step cache the physical parameters.
        self.car.params['mu'] = mu
        self.car.car_params_array[0] = mu
        self.car.car_params_jax = jnp.asarray(self.car.car_params_array)
        np.testing.assert_allclose(float(self.car.car_params_jax[0]),mu,rtol=1e-6)
        np.testing.assert_allclose(self.car.state[self.idx],initial[0,self.idx],atol=1e-6)

    def run(self,name,tag,course,*,seed,mu=.75,nominal=.75,mode="nonlinear",
            contour=False,free=False,iterations=3,horizon=20,restart=False,noise=0.,
            disturbance=0.,fail_at=-1,late_at=-1,gp=None,memory=None,robust=False,
            actor=None,budget=None):
        opt = core.Options()
        opt.mu,opt.iterations,opt.horizon = nominal,iterations,horizon
        opt.contour,opt.free_line,opt.noise,opt.robust = contour,free,noise,robust
        if free and not contour:
            raise ValueError("Autonomous line requires the contour objective")
        start = perf_counter_ns()
        if actor is not None:
            policy = core.Actor(str(actor))
            mode = "SAC"
        else:
            ctrl = core.Controller(course.road,opt,gp or core.Residual(),memory or core.Memory(),
                                   getattr(core.Mode,mode),restart,course.start,course.end)
            ctrl.prepare()
        prep = (perf_counter_ns()-start)/1e6
        self.reset(course,mu)
        # Independent RNG streams. Same seed means the same standardized tape
        # even when different controls produce different trajectories.
        loc,act = [np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(2)]
        steps = round((85 if course.loop else 24)/DT)
        if budget is not None:
            steps = min(budget,steps)
        noise_obs = loc.standard_normal((steps+1,5))*SIGMA
        noise_act = act.standard_normal((steps,2))*disturbance
        estimate = truth = course.start
        previous = (0.,0.)
        status = None
        log = []
        forced = failures = 0
        ticks = 0
        for k in range(steps+1):
            state = self.car.state
            if not np.isfinite(state).all():
                raise RuntimeError(f"{name} invalid simulator state")
            packet = np.r_[state[self.idx],state[self.wheel]]
            exact = course.road.project(packet,truth)  # scoring only
            truth = exact[0]
            ref = course.road.at(truth)
            view = course.road.project(packet+noise_obs[k],estimate)
            estimate = view[0]
            if not status and truth>=course.end:
                status = 'finished'
            if not status and k==steps:
                status = 'budget' if budget is not None else 'timeout'
            if status:
                req = sent = (0.,0.)
                us = lost = count = accepted = slack = 0
            else:
                failed=False
                begin = perf_counter_ns()
                if actor is not None:
                    curves = [course.road.at(estimate+h)[4] for h in PREVIEW]
                    req = policy.step(*view[1:],curves)
                    count = accepted = slack = 0
                else:
                    try:
                        if k==fail_at:  # one malformed measurement at the solver boundary
                            req,report = ctrl.request([*view[:2],np.nan,*view[3:]])
                        else:
                            req,report = ctrl.request(view)
                        count,accepted,slack = report.iterations,report.accepted,report.violation
                    except (ValueError,RuntimeError):
                        failed=True
                        failures+=1
                        req=ctrl.fallback()
                        count = accepted = slack = 0
                us = (perf_counter_ns()-begin)/1e3
                forced += int(k==late_at or k==fail_at)
                lost = bool(k==late_at or us>40000.)
                if k==fail_at and not failed:
                    raise RuntimeError("Expected rejection of a malformed packet")
                if failed:
                    sent=req
                else:
                    sent = (previous if lost else req) if actor is not None else ctrl.acknowledge(req,not lost)
                sent = (float(np.clip(sent[0],-.466,.434)),float(np.clip(sent[1],-6.,6.)))
                previous = sent
            slip = math.atan2(state[self.yidx],max(.1,exact[3]))
            log.append([ticks*.01,*exact,*view,*req,*sent,us,int(lost),count,accepted,slack,
                        slip,ref[7],ref[9],state[self.ridx],state[self.yidx],*packet[:3]])
            if status:
                break
            # Multiplicative process disturbance for original experiments 2.6–2.8 and the GP tracking study.
            applied = np.clip(np.asarray(sent)*(1+noise_act[k]),[-.466,-6.],[.434,6.])
            for _ in range(4):
                result = self.world.step(applied[None,:])
                ticks+=1
                if result["collisions"][0] or self.car.in_collision:
                    status="contact"
                    break
                if result["terminated"]:
                    status="terminated"
                    break
        a = np.rec.fromarrays(np.asarray(log).T,names=COLUMNS)
        info=evaluate(name,tag,course,a,status,seed,mu,nominal,prep,mode,forced)
        if status=="finished" and (a.s[-1]<course.end or np.max(np.diff(a.s))>.6):
            raise RuntimeError("Invalid finish crossing")
        print(f"{name:26s} {status:10s} t={a.t[-1]:6.2f} s={a.s[-1]:7.2f} "
              f"rms={info['rmsCm']:5.2f} cm p95={info['p95Us']:.0f} us late={info['ticksLate']}")
        info["failures"] = failures
        return Trial(info,a)
