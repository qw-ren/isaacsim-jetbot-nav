"""Continuous-action actor and critic shared by the PPO trainers."""

import math

import torch
from torch import nn
from torch.distributions import Normal


class ActorCritic(nn.Module):
    def __init__(self, observation_dim=148):
        super().__init__()

        def network(output_dim):
            layers = nn.Sequential(nn.Linear(observation_dim, 128), nn.Tanh(),
                                   nn.Linear(128, 128), nn.Tanh(), nn.Linear(128, output_dim))
            for layer in layers:
                if isinstance(layer, nn.Linear):
                    nn.init.orthogonal_(layer.weight, math.sqrt(2))
                    nn.init.zeros_(layer.bias)
            return layers

        self.actor = network(2)
        self.critic = network(1)
        nn.init.orthogonal_(self.actor[-1].weight, 0.01)
        nn.init.orthogonal_(self.critic[-1].weight, 1.0)
        self.logstd = nn.Parameter(torch.full((2,), -0.5))

    def distribution(self, obs):
        return Normal(self.actor(obs), self.logstd.clamp(-5, 1).exp())

    def values(self, obs):
        return self.critic(obs).squeeze(-1)

    def sample(self, obs):
        distribution = self.distribution(obs)
        latent = distribution.sample()
        # The tanh Jacobian cancels from the PPO ratio for a fixed action.
        return torch.tanh(latent), latent, distribution.log_prob(latent).sum(-1), self.values(obs)
