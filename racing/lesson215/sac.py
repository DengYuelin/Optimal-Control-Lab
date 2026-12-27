"""Small continuous-action SAC implementation. Only NumPy and CPU JAX required."""
from pathlib import Path
from typing import NamedTuple
import jax
import jax.numpy as jnp
import numpy as np

# Raw input order: lateral and heading error, forward speed, wheel angle, preview.
PREVIEW = (0., .3, .6, 1., 1.6, 2.4)
CENTER = jnp.array([0., 0., 2., 0.] + [0.] * 6)
SCALE = jnp.array([.2, .3, 2., .25] + [1.] * 6)
MID = jnp.array([-.016, 0.])
HALF = jnp.array([.45, 10.])
SIGMA = jnp.array([.02, .02, .01, .03, .005])
HIDDEN = 64
BATCH = 128
GAMMA = .98
TAU = .01
TARGET_ENTROPY = -3.


class Weights(NamedTuple):
    actor: tuple
    critic: tuple
    target: tuple
    log_alpha: jax.Array


class Adam(NamedTuple):
    m: object
    v: object
    t: jax.Array


def init_adam(w):
    zero = jax.tree.map(jnp.zeros_like, w)
    return Adam(zero, zero, jnp.array(0))


def update(w, g, state, lr):
    step = state.t + 1
    m = jax.tree.map(lambda a, b: .9*a + .1*b, state.m, g)
    v = jax.tree.map(lambda a, b: .999*a + .001*b*b, state.v, g)
    rate = lr*jnp.sqrt(1-.999**step)/(1-.9**step)
    params = jax.tree.map(lambda p, a, b: p-rate*a/(jnp.sqrt(b)+1e-8), w, m, v)
    return params, Adam(m, v, step)


def init(key):
    def network(k, sizes, last):
        return tuple((jax.random.normal(w, (i, j))*np.sqrt(2/i)*(last if n == 2 else 1.),
                      jnp.zeros(j)) for n, (i, j, w) in enumerate(
                          zip(sizes[:-1], sizes[1:], jax.random.split(k, 3), strict=True)))
    k, a, b = jax.random.split(key, 3)
    actor = network(k, [10, HIDDEN, HIDDEN, 4], .04)
    critic = tuple(network(x, [12, HIDDEN, HIDDEN, 1], .4) for x in (a, b))
    return Weights(actor, critic, critic, jnp.log(.08))


def opt_init(weights):
    return init_adam(weights.actor), init_adam(weights.critic), init_adam(weights.log_alpha)


def net(model, x):
    for w, b in model[:-1]:
        x = jax.nn.relu(x @ w + b)
    w, b = model[-1]
    return x @ w + b


def greedy(actor, obs):
    return MID + HALF*jnp.tanh(net(actor, (obs-CENTER)/SCALE)[..., :2])


def sample(actor, x, key):
    mu, log_std = jnp.split(net(actor, x), 2, axis=-1)
    log_std = jnp.clip(log_std-1.2, -4., .3)
    eps = jax.random.normal(key, mu.shape)
    raw = mu + jnp.exp(log_std)*eps
    log_jac = 2*(jnp.log(2.)-raw-jax.nn.softplus(-2*raw))
    logp = -.5*(eps**2 + jnp.log(2*jnp.pi)) - log_std - log_jac
    return jnp.tanh(raw), jnp.sum(logp, axis=-1)


def qvalues(critics, x, u):
    pair = jnp.concatenate([x, u], axis=-1)
    return jnp.stack([net(q, pair)[..., 0] for q in critics])


def reward(ds, ey, epsi, action, failure):
    # Per-tick progress and soft margin. No target velocity, slip or ideal line.
    return (jnp.tanh(10*ds) - 8*ey**2 - 1.5*epsi**2 - .08*action[..., 0]**2
            - .15*action[..., 1]**2 - 20*failure)


def transition(obs, action, gain, next_obs, done):
    return jnp.concatenate([(obs-CENTER)/SCALE, action, gain[:, None],
                            (next_obs-CENTER)/SCALE, done[:, None]], axis=-1)


def learn(weights, optim, batch, key, lr=.0004):
    x, u, r, xnext, done = jnp.split(batch, [10, 12, 13, 23], axis=1)
    alpha = jnp.exp(weights.log_alpha)
    next_key, actor_key = jax.random.split(key)
    unext, logp = sample(weights.actor, xnext, next_key)
    qnext = jnp.min(qvalues(weights.target, xnext, unext), axis=0)
    y = r[:, 0] + (1-done[:, 0])*GAMMA*(qnext-alpha*logp)

    def critic_loss(q):
        return jnp.mean((qvalues(q, x, u)-y)**2)

    loss, grad = jax.value_and_grad(critic_loss)(weights.critic)
    q, opt_q = update(weights.critic, grad, optim[1], lr)

    def actor_loss(actor):
        act, log_prob = sample(actor, x, actor_key)
        lower = jnp.min(qvalues(q, x, act), axis=0)
        return jnp.mean(alpha*log_prob-lower), -jnp.mean(log_prob)

    (_, entropy), grad = jax.value_and_grad(actor_loss, has_aux=True)(weights.actor)
    actor, opt_pi = update(weights.actor, grad, optim[0], lr*.6)
    temp, opt_a = update(weights.log_alpha, entropy-TARGET_ENTROPY, optim[2], lr)
    temp = jnp.clip(temp, jnp.log(.005), jnp.log(.5))
    target = jax.tree.map(lambda new, old: TAU*new+(1-TAU)*old, q, weights.target)
    return Weights(actor, q, target, temp), (opt_pi, opt_q, opt_a), (loss, entropy, alpha)


def dump(folder, weights):
    """The actor alone suffices to drive. Critic state is for later practice."""
    root = Path(folder)
    root.mkdir(parents=True, exist_ok=True)
    with (root/'sac.txt').open('w') as f:
        print('OCL_SAC_1', HIDDEN, file=f)
        for block in [CENTER, SCALE, MID, HALF, *jax.tree.leaves(weights.actor)]:
            np.savetxt(f, np.asarray(block).reshape(1, -1), fmt='%.9g')
    with (root/'critic.txt').open('w') as f:
        for block in jax.tree.leaves(weights[1:]):
            np.savetxt(f, np.asarray(block).reshape(1, -1), fmt='%.9g')


def load(folder):
    root = Path(folder)
    template = init(jax.random.PRNGKey(0))

    def unpack(flat, tree):
        leaves, structure = jax.tree.flatten(tree)
        arrays = np.split(flat, np.cumsum([v.size for v in leaves[:-1]]))
        return jax.tree.unflatten(structure, [jnp.asarray(a.reshape(b.shape))
                                               for a, b in zip(arrays, leaves, strict=True)])

    with (root/'sac.txt').open() as f:
        assert f.readline().split() == ['OCL_SAC_1', str(HIDDEN)]
        actor = np.fromstring(f.read(), sep=' ', dtype=np.float32)
    np.testing.assert_array_equal(actor[:24], np.concatenate([CENTER, SCALE, MID, HALF]))
    critic = np.fromstring((root/'critic.txt').read_text(), sep=' ', dtype=np.float32)
    return Weights(unpack(actor[24:], template.actor), *unpack(critic, template[1:]))
