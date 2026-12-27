"""INI deployment, blind practice and acceptance tests. Use via run.sh."""
from collections import deque
from dataclasses import dataclass, replace, asdict
from pathlib import Path
from time import perf_counter_ns
import csv
import sys

import numpy as np
from simulator import Course, Lab, PREVIEW, SIGMA, ROOT, core, save
from final import BUDGET

DATA = ROOT/'data/RCA2'
BUNDLE = DATA/'acceptance'
ACTOR = DATA/'policy/sac.txt'
# Fixed BEFORE searching. This is a classroom stress distribution, not field data.
N_MC = 128
MC_SEED = 220303
TRACE = 't,s,ey,epsi,v,wheel,sh,yh,ph,vh,dh,steer,acc,sent,brake,xCG,yCG,yaw,late,us'


@dataclass(frozen=True)
class Scenario:
    seed: int
    mu: float
    delay: int = 0
    bias: float = 0.
    servo: float = 1.


def population():
    # Draw all parameters independently, plus a fresh localization tape per run.
    rng = np.random.default_rng(MC_SEED)
    for _ in range(N_MC):
        yield Scenario(int(rng.integers(300000, 2**30)), rng.uniform(.48, .75),
                       int(rng.choice([0, 1, 2], p=[.65, .25, .10])), rng.uniform(-.10, .10))


def flight(lab, course, policy, scene, finish):
    """Act with the frozen C++ actor. Only the world and scorer see truth."""
    import jax.numpy as jnp
    lab.reset(course, scene.mu)
    car = lab.car
    car.params['servo_p'] = 21.21*scene.servo
    car.car_params_array[15] = car.params['servo_p']
    car.car_params_jax = jnp.asarray(car.car_params_array)
    np.testing.assert_allclose(float(car.car_params_jax[15]), 21.21*scene.servo, rtol=1e-6)
    steps = 2125     # 85 s outer limit, upstream can terminate earlier
    loc = np.random.default_rng(np.random.SeedSequence(scene.seed).spawn(1)[0])
    noise = loc.standard_normal((steps+1,5))*SIGMA
    fifo = deque([(0., 0.)]*scene.delay)
    estimate = truth = 0.
    state = None
    rows = []
    ticks = 0
    prev = (0., 0.)
    for k in range(steps+1):
        obs = np.r_[car.state[lab.idx], car.state[lab.wheel]]
        if not np.isfinite(obs).all():
            raise ValueError('nonfinite plant state')
        true = course.road.project(obs, truth)
        truth = true[0]
        view = list(course.road.project(obs+noise[k], estimate))
        estimate = view[0]
        view[1] += scene.bias     # persistent lateral bias after localization
        if state is None and truth>=finish:
            state = 'finished'
        if state is None and k==steps:
            state = 'timeout'
        if state is not None:
            rows.append([.01*ticks,*true,*view,0.,0.,0.,0.,*obs[:3],0,0])
            break
        start = perf_counter_ns()
        curves = [course.road.at(estimate+h)[4] for h in PREVIEW]
        req = policy.step(*view[1:],curves)
        us = (perf_counter_ns()-start)/1e3
        late = int(us>40000)
        limited = (max(-.466,min(.434,req[0])),max(-6.,min(6.,req[1])))
        prev = prev if late else limited
        fifo.append(prev)
        applied = fifo.popleft()
        rows.append([.01*ticks,*true,*view,*req,*applied,*obs[:3],late,us])
        command = np.asarray([applied])
        for _ in range(4):
            result = lab.world.step(command)
            ticks += 1
            if result['collisions'][0] or car.in_collision:
                state = 'contact'
                break
            if result['terminated']:
                state = 'terminated'
                break
    a = np.rec.fromarrays(np.asarray(rows).T, names=TRACE)
    # Crossing the finish via a projection jump cannot earn a valid run.
    # Failed episodes retain the original contact label, even if the local
    # projection becomes unreliable as the car leaves the track.
    jump = np.max(np.diff(a.s))
    if state == 'finished' and jump >= .6:
        state = 'projection'
    info = asdict(scene) | dict(status=state, stop=a.s[-1], seconds=a.t[-1],
          valid=a.t[-1] if state=='finished' else float('nan'), peak=max(abs(a.ey)),
          ticksLate=int(a.late.sum()), p95Us=np.percentile(a.us[:-1],95),maxJump=jump)
    return info, a


def trace(path,a):
    np.savetxt(path, np.column_stack([a[n] for n in TRACE.split(',')]),
               delimiter=',',header=TRACE,comments='',fmt='%.10g')


def load_actor(model):
    """Read the exported actor without needing training-only critics."""
    import jax.numpy as jnp
    import sac
    sizes = [10, sac.HIDDEN, sac.HIDDEN, 4]
    with model.open() as f:
        assert f.readline().split() == ['OCL_SAC_1', str(sac.HIDDEN)]
        def read(shape):
            return jnp.asarray(np.fromstring(f.readline(), sep=' ', dtype=np.float32).reshape(shape))
        for x in (sac.CENTER,sac.SCALE,sac.MID,sac.HALF):
            np.testing.assert_array_equal(read(x.shape), x)
        return tuple((read((m,n)),read(n)) for m,n in zip(sizes[:-1],sizes[1:]))


def compare_actions(net,course,log):
    """Replay all nonterminal inputs in JAX. Compare before actuation limits."""
    import jax.numpy as jnp
    import sac
    a = log[:-1]
    kappa = [[course.road.at(s+h)[4] for h in PREVIEW] for s in a.sh]
    obs = np.column_stack((a.yh,a.ph,a.vh,a.dh,kappa))
    # Constant shape to reuse the compiled network across different laps.
    inputs = jnp.asarray(np.pad(obs,((0,2125-len(a)),(0,0))),dtype=jnp.float32)
    reference = np.asarray(sac.greedy(net,inputs))[:len(a)]
    error = np.max(abs(reference-np.column_stack((a.steer,a.acc))),axis=0)
    assert np.max(error)<1e-4, error
    return dict(calls=len(a),angleError=error[0],accelError=error[1])


def transfer(lab, course, out):
    rows = []
    for name in ('fixed','grip','joint'):
        model = out/name/'sac.txt'
        if not model.exists():
            model = BUNDLE/f'actor-{name}.txt'
        policy = core.Actor(str(model))
        net = load_actor(model)
        # Same observation tapes across training arms and plant variants.
        for mu,delay,servo in [(.75,0,1.),(.60,0,1.),(.60,1,1.),(.60,0,.7),(.60,1,.7)]:
            for seed in (2174,2175):
                scene = Scenario(seed,mu,delay,0.,servo)
                info,a = flight(lab,course,policy,scene,course.end)
                rows.append(dict(arm=name)|info|compare_actions(net,course,a))
                save(out/'transfer.csv',rows)
                if name in ('grip','joint') and (mu,delay,servo,seed)==(.60,1,.7,2174):
                    trace(out/f'transfer_{name}.csv',a)
                print(name,mu,delay,servo,seed,info['status'],info['seconds'],flush=True)


def blind(lab,course,out):
    from teacher import speed_course
    adjusted = speed_course(course)
    rows = []
    for mu,seed in ((.53,1601),(.48,1602)):
        spent = k = 0
        def attempt(stage,trial_seed,limit=None):
            name = f'speed_{seed}_{stage}'
            # Match the fixed-reference MPC in advanced/final.blind exactly.
            t = lab.run(name,'speed',adjusted,mu=mu,seed=trial_seed,mode='nonlinear',
                        noise=.18,iterations=4,budget=limit)
            rows.append(dict(stage=stage,prior=spent)|t.info)
            save(out/'blind_speed.csv',rows)
            return t.info['steps']
        attempt('first',seed)
        while spent<BUDGET:
            n = attempt(f'practice{k}',seed*100+k,BUDGET-spent)
            assert n>0
            spent += n
            k += 1
        assert spent==1100
        attempt('post',seed)  # frozen reference and MPC. No practice-based fitting.


def audit(lab,course,out):
    policy = core.Actor(str(ACTOR))
    draws = list(population())
    assert len({x.seed for x in draws})==N_MC
    save(out/'population.csv',[asdict(x) for x in draws])
    # Search changes the next input using the previous result. Same tape per
    # branch. A bracket is local; success need not be monotone in friction.
    search, brackets = [], []
    for delay in (0,1,2):
        for bias in (-.08,0.,.08):
            def check(mu):
                scene = Scenario(220301,mu,delay,bias)
                info,a = flight(lab,course,policy,scene,course.end)
                search.append(dict(id=len(search)+1)|info)
                save(out/'search.csv',search)
                return info,a
            high, low = check(.75),check(.48)
            if high[0]['status']!='finished' or low[0]['status']!='contact':
                continue
            for _ in range(5):
                mid = check(.5*(low[0]['mu']+high[0]['mu']))
                if mid[0]['status']=='finished':
                    high = mid
                else:
                    if mid[0]['status']!='contact':
                        low = None
                        break
                    low = mid
            if low is None:
                continue
            brackets.append((high,low))
            print('bracket',delay,bias,high[0]['mu'],low[0]['mu'],flush=True)
    if not brackets:
        raise RuntimeError('No contact-to-success bracket available')
    # Prefer the lesson's one-tick delay and a nonzero bias for replay.
    high,low = max(brackets,key=lambda b:(b[0][0]['delay']==1,abs(b[0][0]['bias'])))
    save(out/'boundary.csv',[high[0],low[0]])
    for name,(_,log) in zip(('pass','hit'),(high,low)):
        trace(out/f'case_{name}.csv',log)
    # Toggle one factor from the failing case, retaining tape and policy.
    bad = Scenario(**{k:low[0][k] for k in Scenario.__annotations__})
    factors = []
    for key,scene in [('incident',bad),('noBias',replace(bad,bias=0.)),
                      ('noDelay',replace(bad,delay=0)),('highGrip',replace(bad,mu=.75))]:
        summary,_ = flight(lab,course,policy,scene,course.end)
        factors.append(dict(change=key)|summary)
    save(out/'factors.csv',factors)
    rows = []
    for j,scene in enumerate(draws):
        summary,_ = flight(lab,course,policy,scene,course.end)
        rows.append(dict(id=j+1)|summary)
        if len(rows)%8==0:
            save(out/'montecarlo.csv',rows)
            print('independent',len(rows),'failures',sum(x['status']!='finished' for x in rows),flush=True)


def regression(lab,course,out):
    policy = core.Actor(str(ACTOR))
    with (BUNDLE/'boundary.csv').open() as stream:
        cases = list(csv.DictReader(stream))
    assert len(cases)==2 and [x['status'] for x in cases]==['finished','contact']
    rows = []
    for key,row in zip(('pass','hit'),cases):
        scene = Scenario(int(row['seed']),float(row['mu']),int(row['delay']),float(row['bias']))
        info,run = flight(lab,course,policy,scene,course.end)
        old = np.genfromtxt(BUNDLE/f'case_{key}.csv',delimiter=',',names=True)
        assert info['status']==row['status'] and len(run)==len(old)
        fields = ['s','ey','v','wheel','sent','brake','xCG','yCG']
        err = max(np.max(abs(run[n]-old[n])) for n in fields)
        assert err < 1e-5, (key,err)
        rows.append(dict(caseID=key,maxDiff=err)|info)
        print('replayed',key,len(run),'samples, max error',err)
    save(out/'regression.csv',rows)


if __name__=='__main__':
    output,phase = sys.argv[1:]
    road = Course(np.loadtxt(DATA/'advanced/lap.csv',delimiter=','),True)
    dict(transfer=transfer,blind=blind,audit=audit,regression=regression)[phase](Lab(),road,Path(output))
