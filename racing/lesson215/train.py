"""Train SAC against the same sim1 JAX vehicle, using local Frenet coordinates."""
import argparse
import csv
from pathlib import Path
import time

import numpy as np
import jax
import jax.numpy as jnp

from utilities.Settings import Settings
from utilities.car_files.vehicle_parameters import VehicleParameters
from sim.f110_sim.envs.dynamic_model_pacejka_jax import car_dynamics_pacejka_jax
from sac import (BATCH, CENTER, HALF, MID, PREVIEW, SCALE, SIGMA, dump, greedy, init,
                 learn, opt_init, reward, sample, transition)

ROOT = Path(__file__).resolve().parents[2]
ENV = 8
CAPACITY = 65536
CHUNK = 1000
WARM = 500
VAL_N = 10
VAL_T = 1600
Settings.MOTOR_PID_IN_CAR_MODEL = False
Settings.SURFACE_FRICTION = .75
CAR = jnp.array(VehicleParameters('sim1_car_parameters.yml').to_np_array())
LR = CAR[2]


def map_curvature():
    # Use geometric input only, reversing the source for the course direction.
    xy = np.loadtxt(ROOT/'data/RCA2/centerline.csv', delimiter=',')[::-1, :2]
    d = np.roll(xy, -1, axis=0)-xy
    ds = np.linalg.norm(d, axis=-1)
    psi = np.arctan2(d[:, 1], d[:, 0])
    angle = psi-np.roll(psi, 1)
    k = np.arctan2(np.sin(angle), np.cos(angle))/(.5*(ds+np.roll(ds, 1)))
    k = sum(np.roll(k, i) for i in range(-2, 3))/5
    grid = np.linspace(0, ds.sum(), len(ds), endpoint=False)
    table = np.interp(grid, np.r_[0, ds.cumsum()], np.r_[k, k[0]])
    return jnp.array(table), float(ds.sum())


CURVE, LENGTH = map_curvature()


def curvature(s):
    x = s*CURVE.size/LENGTH
    i = jnp.floor(x).astype(jnp.int32)
    return CURVE[i % CURVE.size]*(1-(x-i)) + CURVE[(i+1) % CURVE.size]*(x-i)


def reset(key):
    u = jax.random.uniform(key, (7, ENV))
    z = jnp.zeros(ENV)
    return jnp.stack([u[0]*LENGTH, .24*(u[1]-.5), .30*(u[2]-.5),
                      jnp.where(u[3] < .25, 0., u[4]*3.2), z, z, z,
                      jnp.where(u[5] < .5, .6, .75), z], axis=-1)


def observe(state, key):
    estimate = state[:, :5] + SIGMA*jax.random.normal(key, state[:, :5].shape)
    preview = curvature(estimate[:, :1]+jnp.array(PREVIEW))
    return jnp.concatenate([estimate[:, 1:], preview], axis=-1)


def vehicle(row, action):
    s, ey, epsi, vx, wheel, vy, rate, mu, age = row
    co, si = jnp.cos(epsi), jnp.sin(epsi)
    # Local track tangent frame at old rear axle. The plant uses CG coordinates.
    car = jnp.array([rate, vx, vy, epsi, co, si, LR*co, LR*si, 0., wheel])
    out = car_dynamics_pacejka_jax(car, MID+HALF*action, CAR.at[0].set(mu), .04,
                                    intermediate_steps=4, ode_model='ODE:ks_pacejka')
    rate, vx, vy, angle, co, si, x, y, _, wheel = out
    dx = x-LR*co
    dy = y-LR*si
    # Local constant-curvature arc approximation, re-anchored every 40 ms.
    k = curvature(s+.5*dx)
    ds = dx/jnp.maximum(.5, 1-k*(ey+dy))
    ey = ey+dy-.5*k*ds*dx
    epsi = angle-k*ds
    new = jnp.array([s+ds, ey, epsi, vx, wheel, vy, rate, mu, age+1])
    failure = (jnp.abs(ey)>.55) | (jnp.abs(epsi)>1.2) | (vx<-.4)
    return new, ds, failure


def train_step(carry, _):
    weights, optim, env, obs, data, n, rng = carry
    rng, actor_key, obs_key, start_key, batch_key, grad_key = jax.random.split(rng, 6)
    act, _ = sample(weights.actor, (obs-CENTER)/SCALE, actor_key)
    after, ds, failure = jax.vmap(vehicle)(env, act)
    restart = failure | (after[:, -1]>=600)
    new = jnp.where(restart[:, None], reset(start_key), after)
    obs_next = observe(new, obs_key)
    gain = reward(ds, after[:, 1], after[:, 2], act, failure)
    rows = transition(obs, act, gain, observe(after, obs_key), failure)
    data = jax.lax.dynamic_update_slice(data, rows, ((n*ENV) % CAPACITY, 0))
    indices = jax.random.randint(batch_key, (BATCH,), 0, jnp.minimum((n+1)*ENV, CAPACITY))
    updated, opt, stats = jax.lax.cond(
        n>=WARM,
        lambda: learn(weights, optim, data[indices], grad_key),
        lambda: (weights, optim, (0., 0., 0.)))
    metrics = jnp.array([ds.sum(), failure.sum(), restart.sum(), gain.mean(), *stats])
    return (updated, opt, new, obs_next, data, n+1, rng), metrics


@jax.jit
def validate(actor, rng):
    # Fixed development starts; separate from the external held-out INI benchmark.
    starts = jnp.zeros((VAL_N, 9)).at[:, 0].set(jnp.arange(VAL_N)*LENGTH/VAL_N)
    starts = starts.at[:, 7].set(jnp.where(jnp.arange(VAL_N) % 2, .75, .60))

    def step(carry, rnd):
        scene, stop, count = carry
        action = (greedy(actor, observe(scene, rnd))-MID)/HALF
        new, _, fail = jax.vmap(vehicle)(scene, action)
        scene = jnp.where(stop[:, None], scene, new)
        end = stop | fail | ((scene[:, 0]-starts[:, 0])>=LENGTH)
        return (scene, end, count+(~stop)), ()

    state = (starts, jnp.zeros(VAL_N, dtype=bool), jnp.zeros(VAL_N, dtype=jnp.int32))
    (final, _, count), _ = jax.lax.scan(step, state, jax.random.split(rng, VAL_T))
    progress = final[:, 0]-starts[:, 0]
    fraction = jnp.clip(progress/LENGTH, 0., 1.)
    return jnp.mean(progress>=LENGTH), jnp.mean(fraction), jnp.mean(progress/(.04*count)), count.sum()


def train(args):
    start = time.monotonic()
    rng, wkey, ekey, okey = jax.random.split(jax.random.PRNGKey(args.seed), 4)
    weights = init(wkey)
    env = reset(ekey)
    carry = (weights, opt_init(weights), env, observe(env, okey),
             jnp.zeros((CAPACITY, 24)), jnp.array(0), rng)
    run = jax.jit(lambda x: jax.lax.scan(train_step, x, None, length=CHUNK))
    best = -np.inf
    args.out.mkdir(parents=True, exist_ok=True)
    print(f'RCA2 length {LENGTH:.3f} m, seed {args.seed}, environments {ENV}', flush=True)
    with (args.out/'training.csv').open('w', newline='') as stream:
        log = csv.writer(stream, lineterminator='\n')
        log.writerow(['seed', 'steps', 'updates', 'distance', 'failures', 'episodes', 'reward',
                      'critic_mse', 'entropy', 'alpha', 'val_finish', 'val_progress', 'val_speed',
                      'val_steps', 'selected', 'elapsed_s'])
        for i in range(1, args.chunks+1):
            carry, metrics = run(carry)
            m = np.asarray(metrics)
            if not np.isfinite(m).all():
                raise ValueError('Nonfinite training metric')
            done, progress, speed, test_steps = map(float, validate(carry[0].actor, jax.random.PRNGKey(2152)))
            score = 5*done + 2*progress + speed*progress
            selected = score > best
            if selected:
                best = score
                dump(args.out, carry[0])
            elapsed = time.monotonic()-start
            log.writerow([args.seed, i*ENV*CHUNK, i*CHUNK-WARM, *m[:, :3].sum(0),
                          *m[:, 3:].mean(0), done, progress, speed, int(test_steps), int(selected), elapsed])
            stream.flush()
            print(f'{i:3} {i*ENV*CHUNK:7} steps in {elapsed:6.1f}s | reward {m[:,3].mean():.3f} '
                  f'alpha {m[:,6].mean():.3f} | complete {done:.2f} progress {progress:.3f} '
                  f'speed {speed:.2f} {"*" if selected else ""}', flush=True)


if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('--out', type=Path, default=ROOT/'results/lesson-2.15/sac')
    cli.add_argument('--chunks', type=int, default=180)
    cli.add_argument('--seed', type=int, default=2151)
    train(cli.parse_args())
