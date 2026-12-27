"""Three fully trained actors, matched updates, different reset distributions."""
import csv
from pathlib import Path
import subprocess
import sys
from time import perf_counter

import jax
import jax.numpy as jnp
import numpy as np
import train as base
import sac
from verify import verify

ARMS = ('fixed', 'grip', 'joint')
CHUNKS = 180
SEED = 2171
# Preserve sim1, the 10 observations, SAC, reward and global clipping convention.
# FIFO and servo live inside the environment, hidden from the actor.
ZERO_ACTION = -sac.MID/sac.HALF
GAIN = 15
assert np.isclose(base.CAR[GAIN], 21.21)


def reset(key, arm):
    scene = base.reset(key)
    d, g = jax.random.uniform(jax.random.fold_in(key, 1), (2, base.ENV))
    mu = jnp.where(arm == 0, .75, scene[:, 7])
    delay = (arm == 2) & (d < .5)
    servo = jnp.where(arm == 2, .65+.60*g, 1.)
    return scene.at[:, 7].set(mu), delay, servo, jnp.tile(ZERO_ACTION, (base.ENV, 1))


def vehicle(row, action, servo):
    # Same Frenet approximation as lesson215/train.vehicle. The simulator's
    # proportional servo gain, not a controller gain, changes between episodes.
    s, ey, epsi, vx, wheel, vy, rate, mu, age = row
    co, si = jnp.cos(epsi), jnp.sin(epsi)
    car = jnp.array([rate, vx, vy, epsi, co, si, base.LR*co, base.LR*si, 0., wheel])
    params = base.CAR.at[0].set(mu).at[GAIN].multiply(servo)
    physical = jnp.clip(sac.MID+sac.HALF*action, jnp.array([-.466, -6.]), jnp.array([.434, 6.]))
    out = base.car_dynamics_pacejka_jax(car, physical, params, .04,
                                      intermediate_steps=4, ode_model='ODE:ks_pacejka')
    rate, vx, vy, angle, co, si, x, y, _, wheel = out
    dx, dy = x-base.LR*co, y-base.LR*si
    k = base.curvature(s+.5*dx)
    ds = dx/jnp.maximum(.5, 1-k*(ey+dy))
    ey = ey+dy-.5*k*ds*dx
    epsi = angle-k*ds
    new = jnp.array([s+ds, ey, epsi, vx, wheel, vy, rate, mu, age+1])
    return new, ds, (jnp.abs(ey)>.55) | (jnp.abs(epsi)>1.2) | (vx<-.4)


def step(carry, _):
    weights, opt, env, obs, data, n, rng, arm = carry
    scene, delay, gain, previous = env
    rng, act_key, obs_key, reset_key, batch_key, grad_key = jax.random.split(rng, 6)
    act, _ = sac.sample(weights.actor, (obs-sac.CENTER)/sac.SCALE, act_key)
    applied = jnp.where(delay[:, None], previous, act)
    after, ds, fail = jax.vmap(vehicle)(scene, applied, gain)
    restart = fail | (after[:, -1] >= 600)
    current = (after, delay, gain, act)
    env = tuple(jnp.where(restart[:, None] if a.ndim == 2 else restart, b, a)
                for a, b in zip(current, reset(reset_key, arm)))
    reward = sac.reward(ds, after[:, 1], after[:, 2], act, fail)
    rows = sac.transition(obs, act, reward, base.observe(after, obs_key), fail)
    data = jax.lax.dynamic_update_slice(data, rows, ((n*base.ENV) % base.CAPACITY, 0))
    idx = jax.random.randint(batch_key, (sac.BATCH,), 0, jnp.minimum((n+1)*base.ENV, base.CAPACITY))
    updated, opt, stats = jax.lax.cond(n >= base.WARM,
        lambda: sac.learn(weights, opt, data[idx], grad_key),
        lambda: (weights, opt, (0., 0., 0.)))
    metrics = jnp.array([fail.sum(), reward.mean(), *stats, delay.mean(),
                         gain.min(), gain.max(), (scene[:, 7] < .7).mean()])
    return (updated, opt, env, base.observe(env[0], obs_key), data, n+1, rng, arm), metrics


def parity(model, exe, out):
    verify(exe, out)
    obs = np.random.default_rng(2173).uniform([-.55, -.8, 0, -.466]+[-1.2]*6,
                [.55, .8, 5, .434]+[1.2]*6, (2048, 10)).astype('f')
    raw = ''.join(' '.join(map(str, x.astype(float)))+'\n' for x in obs)
    p = subprocess.run([exe, out/'sac.txt'], input=raw, text=True, capture_output=True, check=True)
    cpp = np.fromstring(p.stdout, sep=' ').reshape(-1, 2)
    jax_actions = np.asarray(sac.greedy(model.actor, jnp.asarray(obs)))
    err = np.max(abs(jax_actions-cpp), axis=0)
    assert np.max(err) < 1e-4
    return list(err)


def train(out, exe):
    run = jax.jit(lambda x: jax.lax.scan(step, x, None, length=base.CHUNK))
    # Every branch is trained from the same random initialization. Validation
    # uses only the common nominal-actuator task; never score on deployment data.
    with (out/'domains.csv').open('w', newline='') as f, (out/'parity.csv').open('w', newline='') as pf:
        w = csv.writer(f, lineterminator='\n')
        pw = csv.writer(pf, lineterminator='\n')
        pw.writerow(['arm','vectors','angleError','accelError'])
        w.writerow(['arm','chunk','steps','updates','contacts','reward','mse','entropy','alpha',
                    'delayedFraction','minServo','maxServo','lowGripFraction',
                    'validationFinish','validationProgress','validationSpeed','selected'])
        for arm, label in enumerate(ARMS):
            rng, wk, ek, ok = jax.random.split(jax.random.PRNGKey(SEED), 4)
            weights = sac.init(wk)
            env = reset(ek, jnp.array(arm))
            carry = (weights, sac.opt_init(weights), env, base.observe(env[0], ok),
                     jnp.zeros((base.CAPACITY, 24)), jnp.array(0), rng, jnp.array(arm))
            best = -np.inf
            start = perf_counter()
            for k in range(1, CHUNKS+1):
                carry, stats = run(carry)
                m = np.asarray(stats)
                assert np.isfinite(m).all()
                done, progress, speed, _ = map(float, base.validate(carry[0].actor, jax.random.PRNGKey(2172)))
                score = 5*done+2*progress+speed*progress
                selected = score > best
                if selected:
                    best = score
                    sac.dump(out/label, carry[0])
                w.writerow([label, k, k*base.CHUNK*base.ENV, k*base.CHUNK-base.WARM,
                            int(m[:,0].sum()), *m[:,1:6].mean(axis=0), m[:,6].min(), m[:,7].max(),
                            m[:,8].mean(), done, progress, speed, int(selected)])
                f.flush()
                if k % 10 == 0 or k == 1:
                    print(label,k,round(perf_counter()-start,1),done,progress,speed, flush=True)
            err = parity(sac.load(out/label), exe, out/label)
            pw.writerow([label,2048,*err])
            pf.flush()


if __name__ == '__main__':
    train(Path(sys.argv[1]), Path(sys.argv[2]))
