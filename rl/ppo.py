# SPDX-License-Identifier: GPL-3.0-only
"""Minimal PPO (clipped surrogate, GAE, adaptive-KL learning rate).

Follows the rsl_rl recipe used for legged robots: separate actor and critic MLPs,
state-independent action std, observation normalisation, value clipping and a
learning rate that backs off whenever an update moves the policy too far.
One PPO instance per skill; they never share weights.
"""

import numpy as np
import torch
from torch import nn


class RunningNorm:
    """Running mean/variance of observations; frozen inside an update."""

    def __init__(self, dim):
        self.mean = np.zeros(dim)
        self.var = np.ones(dim)
        self.count = 1e-4

    def update(self, x):
        bm, bv, bc = x.mean(0), x.var(0), len(x)
        delta = bm - self.mean
        tot = self.count + bc
        self.mean = self.mean + delta * bc / tot
        self.var = (self.var * self.count + bv * bc + delta**2 * self.count * bc / tot) / tot
        self.count = tot

    def __call__(self, x):
        return np.clip((x - self.mean) / np.sqrt(self.var + 1e-8), -5, 5).astype(np.float32)

    def state(self):
        return dict(mean=self.mean.tolist(), var=self.var.tolist(), count=self.count)

    def load(self, d):
        self.mean, self.var, self.count = np.array(d["mean"]), np.array(d["var"]), d["count"]


def mlp(i, o, hidden):
    layers, last = [], i
    for h in hidden:
        layers += [nn.Linear(last, h), nn.ELU()]
        last = h
    layers.append(nn.Linear(last, o))
    return nn.Sequential(*layers)


class ActorCritic(nn.Module):
    def __init__(self, obs_dim, act_dim, init_std=0.8, actor_dim=None, hidden=(256, 128)):
        super().__init__()
        # From environment version 8 the actor sees only the first actor_dim observations,
        # the ones the real robot has; the critic, used only in training, sees all of them.
        self.actor_dim = actor_dim or obs_dim
        self.actor = mlp(self.actor_dim, act_dim, hidden)
        self.critic = mlp(obs_dim, 1, (256, 128))
        self.log_std = nn.Parameter(torch.full((act_dim,), float(np.log(init_std))))
        # Small final layer so iteration-1 behaviour is driven by exploration noise
        # around the standing pose rather than by an arbitrary random mean.
        nn.init.uniform_(self.actor[-1].weight, -0.01, 0.01)
        nn.init.zeros_(self.actor[-1].bias)

    def dist(self, obs):
        mu = self.actor(obs[..., :self.actor_dim])
        return torch.distributions.Normal(mu, self.log_std.exp().expand_as(mu))


class PPO:
    def __init__(self, obs_dim, act_dim, n_envs, horizon, lr=5e-4, gamma=0.99, lam=0.95,
                 clip=0.2, epochs=5, minibatches=4, entropy=0.004, desired_kl=0.01, init_std=0.8,
                 actor_dim=None, hidden=(256, 128)):
        self.net = ActorCritic(obs_dim, act_dim, init_std, actor_dim, hidden)
        self.opt = torch.optim.Adam(self.net.parameters(), lr=lr)
        self.lr, self.gamma, self.lam, self.clip = lr, gamma, lam, clip
        self.epochs, self.minibatches, self.entropy, self.desired_kl = epochs, minibatches, entropy, desired_kl
        self.norm = RunningNorm(obs_dim)
        T, N = horizon, n_envs
        self.buf = dict(
            obs=np.zeros((T, N, obs_dim), np.float32), act=np.zeros((T, N, act_dim), np.float32),
            logp=np.zeros((T, N), np.float32), val=np.zeros((T, N), np.float32),
            rew=np.zeros((T, N), np.float32), done=np.zeros((T, N), np.float32),
        )
        self.T, self.N, self.step_i = T, N, 0

    @torch.no_grad()
    def act(self, raw_obs, deterministic=False):
        self.norm.update(raw_obs)
        o = self.norm(raw_obs)
        ot = torch.from_numpy(o)
        d = self.net.dist(ot)
        a = d.mean if deterministic else d.sample()
        self._pending = (o, a.numpy(), d.log_prob(a).sum(-1).numpy(), self.net.critic(ot).squeeze(-1).numpy())
        return a.numpy()

    @torch.no_grad()
    def policy_only(self, raw_obs, deterministic=True):
        """Inference without touching the normaliser or the rollout buffer."""
        d = self.net.dist(torch.from_numpy(self.norm(raw_obs)))
        return (d.mean if deterministic else d.sample()).numpy()

    def record(self, rew, done, timeout):
        o, a, lp, v = self._pending
        b, t = self.buf, self.step_i
        # Time-limit truncation is not failure: bootstrap with the value estimate.
        rew = rew + self.gamma * v * timeout
        b["obs"][t], b["act"][t], b["logp"][t], b["val"][t] = o, a, lp, v
        b["rew"][t], b["done"][t] = rew, done
        self.step_i += 1

    def update(self, last_raw_obs):
        b = self.buf
        with torch.no_grad():
            last_v = self.net.critic(torch.from_numpy(self.norm(last_raw_obs))).squeeze(-1).numpy()
        adv = np.zeros_like(b["rew"])
        gae = 0
        for t in reversed(range(self.T)):
            nv = last_v if t == self.T - 1 else b["val"][t + 1]
            nonterm = 1.0 - b["done"][t]
            delta = b["rew"][t] + self.gamma * nv * nonterm - b["val"][t]
            gae = delta + self.gamma * self.lam * nonterm * gae
            adv[t] = gae
        ret = adv + b["val"]
        flat = lambda x: torch.from_numpy(x.reshape(self.T * self.N, *x.shape[2:]))
        O, A, LP, V, R, ADV = map(flat, (b["obs"], b["act"], b["logp"], b["val"], ret, adv))
        total = self.T * self.N
        mb = total // self.minibatches
        stats = []
        for _ in range(self.epochs):
            perm = torch.randperm(total)
            for k in range(self.minibatches):
                i = perm[k * mb:(k + 1) * mb]
                d = self.net.dist(O[i])
                lp = d.log_prob(A[i]).sum(-1)
                with torch.no_grad():
                    # Adaptive learning rate keyed on the true KL between old and new policy.
                    old_std = torch.exp(self.net.log_std).detach()
                    kl = (LP[i] - lp).mean().abs().item()
                    if kl > 2 * self.desired_kl:
                        self.lr = max(1e-5, self.lr / 1.5)
                    elif kl < self.desired_kl / 2:
                        self.lr = min(1e-3, self.lr * 1.5)
                    for g in self.opt.param_groups:
                        g["lr"] = self.lr
                adv_i = ADV[i]
                adv_i = (adv_i - adv_i.mean()) / (adv_i.std() + 1e-8)
                ratio = torch.exp(lp - LP[i])
                pg = -torch.min(ratio * adv_i, torch.clamp(ratio, 1 - self.clip, 1 + self.clip) * adv_i).mean()
                v = self.net.critic(O[i]).squeeze(-1)
                v_clip = V[i] + (v - V[i]).clamp(-self.clip, self.clip)
                vl = torch.max((v - R[i]) ** 2, (v_clip - R[i]) ** 2).mean()
                ent = d.entropy().sum(-1).mean()
                loss = pg + 0.5 * vl - self.entropy * ent
                self.opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(self.net.parameters(), 1.0)
                self.opt.step()
                stats.append((pg.item(), vl.item(), kl))
        self.step_i = 0
        s = np.mean(stats, 0)
        return dict(pg=float(s[0]), vloss=float(s[1]), kl=float(s[2]), lr=self.lr,
                    std=float(self.net.log_std.detach().exp().mean()))

    def state(self):
        return dict(net=self.net.state_dict(), norm=self.norm.state())

    def load(self, st):
        """Load a saved policy, whatever its size: the layers are rebuilt to fit it."""
        w = [st["net"][k] for k in ("actor.0.weight", "actor.2.weight", "actor.4.weight")]
        dims = (st["net"]["critic.0.weight"].shape[1], w[0].shape[1], (w[0].shape[0], w[1].shape[0]))
        have = (self.net.critic[0].in_features, self.net.actor_dim, tuple(l.out_features for l in self.net.actor[:4:2]))
        if dims != have:
            assert self.N == 1, "a policy of another size can only be loaded for playing, not for training"
            self.net = ActorCritic(dims[0], w[2].shape[0], 0.5, dims[1], dims[2])
        self.net.load_state_dict(st["net"])
        self.norm.load(st["norm"])
