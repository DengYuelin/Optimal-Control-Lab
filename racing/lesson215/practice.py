"""Generate one local development trajectory to exercise the practice CLI."""
import argparse
import csv
from pathlib import Path

import jax
import jax.numpy as jnp
import numpy as np

from adapt import BASE, FIELDS
from sac import HALF, MID, greedy, load
from train import LENGTH, VAL_T, observe, vehicle, ROOT


@jax.jit
def rollout(actor, rng, clip, mu, start):
    def tick(state, key):
        obs = observe(state[None, :], key)[0]
        raw = greedy(actor, obs)
        actual = raw.at[1].set(jnp.clip(raw[1], -clip, clip))
        after, ds, failure = vehicle(state, (actual-MID)/HALF)
        return after, (state[0], obs, raw, actual, ds, failure)
    initial = jnp.zeros(9).at[7].set(mu).at[0].set(start)
    return jax.lax.scan(tick, initial, jax.random.split(rng, VAL_T+1))[1]


def assessment(base, file, clip):
    """Fixed, untouched actor. This test has no say in checkpoint selection."""
    actor = load(base).actor
    file.parent.mkdir(parents=True, exist_ok=True)
    with file.open('w', newline='') as stream:
        log = csv.writer(stream, lineterminator='\n')
        log.writerow(['seed', 'start_m', 'mu', 'accel_cap', 'ticks', 'finish', 'failure',
                      'progress_m', 'time_s', 'mean_mps', 'clipped_ticks'])
        for i in range(6):
            start = LENGTH*(i+.5)/6
            seed = 21560+i
            for mu in (.60, .75):
                s, _, raw, _, ds, failure = map(np.asarray, rollout(
                    actor, jax.random.PRNGKey(seed), clip, mu, start))
                finish = s+ds>=start+LENGTH
                stop = np.flatnonzero(finish | failure)
                n = int(stop[0])+1 if len(stop) else VAL_T
                distance = float(s[n])-start
                success = bool(finish[n-1] and not failure[n-1])
                log.writerow([seed, start, mu, clip, n, int(success), int(failure[n-1]),
                              distance, n*.04, distance/(n*.04), np.sum(abs(raw[:n, 1])>clip)])
                print(f'mu={mu:.2f} seed={seed} finish={success}, {n} ticks, {distance:.2f} m')


def practice(base, file, clip):
    s, obs, raw, action, ds, failure = map(np.asarray, rollout(
        load(base).actor, jax.random.PRNGKey(2155), clip, .75, 0.))
    stop = np.flatnonzero((s+ds>=LENGTH) | failure)
    n = int(stop[0])+1 if len(stop) else VAL_T
    file.parent.mkdir(parents=True, exist_ok=True)
    with file.open('w', newline='') as stream:
        log = csv.writer(stream, lineterminator='\n')
        log.writerow(FIELDS)
        for i in range(n):
            log.writerow([s[i], *obs[i], *action[i], ds[i], int(failure[i])])
        log.writerow([s[n], *obs[n], 0, 0, 0, 0])
    print(f'{file}: {n} controls, progress {s[n]:.2f} m, failure {failure[n-1]}, '
          f'peak |acceleration| {np.max(abs(raw[:n,1])):.3f}, '
          f'|a|>6 on {np.sum(abs(raw[:n,1])>6)} ticks.')


if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('--base', type=Path, default=BASE)
    cli.add_argument('--out', type=Path)
    cli.add_argument('--assessment', action='store_true')
    cli.add_argument('--clip', type=float, default=10.)
    args = cli.parse_args()
    if args.assessment:
        assessment(args.base, args.out or ROOT/'results/lesson-2.15/frozen.csv', args.clip)
    else:
        practice(args.base, args.out or ROOT/'results/lesson-2.15/practice.csv', args.clip)
