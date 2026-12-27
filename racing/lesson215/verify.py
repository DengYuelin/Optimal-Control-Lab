"""Replay observations through the deterministic Python actor and the C++ header."""
import argparse
import io
from pathlib import Path
import subprocess
import numpy as np
import jax.numpy as jnp
from sac import CENTER, HALF, MID, SCALE, greedy, load


def verify(exe, folder):
    model = load(folder)
    random = np.random.default_rng(2153)
    obs = random.uniform([-.55, -.8, 0, -.466] + [-1.2]*6,
                         [.55, .8, 5, .434] + [1.2]*6, size=(2048, 10)).astype('f')
    obs[0] = 0.
    trained = np.asarray(greedy(model.actor, jnp.asarray(obs)))
    # Same exported float32 parameters promoted to float64 for accumulation in C++.
    x = (obs.astype(float)-np.asarray(CENTER))/np.asarray(SCALE)
    for i, (w, b) in enumerate(model.actor):
        x = x@np.asarray(w) + np.asarray(b)
        if i < 2:
            x = np.maximum(0, x)
    ref = np.asarray(MID)+np.asarray(HALF)*np.tanh(x[:, :2])
    ref = np.clip(ref, [-.466, -10.], [.434, 10.])
    stream = io.StringIO()
    np.savetxt(stream, obs)
    completed = subprocess.run([exe, folder/'sac.txt'], check=True,
                               text=True, input=stream.getvalue(), capture_output=True)
    actual = np.loadtxt(io.StringIO(completed.stdout))
    np.testing.assert_allclose(actual, ref, atol=1e-10, rtol=0)
    np.testing.assert_allclose(actual, trained, atol=1e-4, rtol=0)
    print(f'PASS {len(obs)} observation vectors, max |C++ - NumPy| '
          f'{np.max(abs(actual-ref),axis=0)}, max |C++ - float32 JAX| '
          f'{np.max(abs(actual-trained),axis=0)}')


if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('exe', type=Path)
    cli.add_argument('--folder', type=Path,
                     default=Path(__file__).resolve().parents[2]/'data/RCA2/policy')
    args = cli.parse_args()
    verify(args.exe, args.folder)
