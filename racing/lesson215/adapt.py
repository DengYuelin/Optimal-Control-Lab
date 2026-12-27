"""Short, uniform-replay SAC practice on recorded INI transitions only."""
import argparse
import csv
from pathlib import Path
import time
import jax
import jax.numpy as jnp
import numpy as np
from sac import BATCH, HALF, MID, dump, greedy, learn, load, opt_init, reward, transition

BASE = Path(__file__).resolve().parents[2]/'data/RCA2/policy'
FIELDS = 's ey epsi vx wheel k0 k1 k2 k3 k4 k5 steer accel ds done'.split()


def episode(file):
    with Path(file).open() as stream:
        reader = csv.DictReader(stream)
        arr = np.asarray([[float(row[k]) for k in FIELDS] for row in reader], dtype=np.float32)
    if len(arr)<2 or not np.isfinite(arr).all():
        raise ValueError(f'Expect at least two finite records in {file}')
    if np.any(arr[:-2, -1]) or np.any(arr[-1, 11:]) or arr[-2, -1] not in (0., 1.):
        raise ValueError(f'One episode per file, append final observation with four zeros: {file}')
    obs = jnp.asarray(arr[:, 1:11])
    action = (jnp.asarray(arr[:-1, 11:13])-MID)/HALF
    if np.any(np.abs(np.asarray(action))>1.00001):
        raise ValueError('Expected physical steering radians and acceleration m/s^2 within limits')
    end = jnp.asarray(arr[:-1, -1])
    gain = reward(jnp.asarray(arr[:-1, -2]), obs[1:, 0], obs[1:, 1], action, end)
    return transition(obs[:-1], action, gain, obs[1:], end), obs[:-1]


def adapt(inputs, out, base=BASE, seed=2154):
    """Persist a new policy. Each input has a header and final observation."""
    out, base = Path(out), Path(base)
    if out.resolve() == base.resolve():
        raise ValueError('Keep the frozen source policy separate')
    started = time.monotonic()
    batches, observations = zip(*(episode(f) for f in inputs), strict=True)
    history = jnp.concatenate(batches, axis=0)
    examples = jnp.concatenate(observations, axis=0)
    steps = min(160, max(1, len(history)//8))
    weights = load(base)
    before = greedy(weights.actor, examples)

    def improve(carry, key):
        w, optim = carry
        k1, k2 = jax.random.split(key)
        i = jax.random.randint(k1, (BATCH,), 0, len(history))
        w, optim, info = learn(w, optim, history[i], k2, lr=.00004)
        return (w, optim), info

    keys = jax.random.split(jax.random.PRNGKey(seed), steps)
    (new, _), (loss, entropy, alpha) = jax.lax.scan(improve, (weights, opt_init(weights)), keys)
    diff = np.asarray(greedy(new.actor, examples)-before)
    if not np.isfinite(diff).all() or not np.isfinite(loss).all():
        raise ValueError('Non-finite practice update')
    dump(out, new)
    with (out/'adaptation.csv').open('w', newline='') as stream:
        log = csv.writer(stream, lineterminator='\n')
        log.writerow(['seed', 'episodes', 'interactions', 'failures', 'updates', 'critic_mse',
                      'entropy', 'alpha', 'steer_rms_change', 'accel_rms_change', 'elapsed_s'])
        log.writerow([seed, len(inputs), len(history), int(history[:, -1].sum()), steps,
                      float(loss.mean()), float(entropy.mean()), float(alpha.mean()),
                      *np.sqrt(np.mean(diff**2, axis=0)), time.monotonic()-started])
    print(f'SAC adapted on {len(history)} transitions in {steps} updates: {out}')
    return out/'sac.txt'


if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('--input', type=Path, action='append', required=True)
    cli.add_argument('--out', type=Path, required=True)
    cli.add_argument('--base', type=Path, default=BASE)
    cli.add_argument('--seed', type=int, default=2154)
    args = cli.parse_args()
    adapt(args.input, args.out, args.base, args.seed)
