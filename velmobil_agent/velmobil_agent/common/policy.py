from abc import ABC, abstractmethod
from typing import Callable
import jax.numpy as jnp 
import flax.linen as nn
import tensorflow_probability.substrates.jax as tfp
from flax.linen.initializers import constant
from sbx.ppo.policies import Actor, Critic


tfd = tfp.distributions



class MLP(nn.Module):
    net_arch: tuple
    activation_fn: Callable[[jnp.ndarray], jnp.ndarray] = nn.tanh

    @nn.compact
    def __call__(self, x: jnp.ndarray) -> jnp.ndarray:
        for unit_number in self.net_arch:
            x = nn.Dense(unit_number)(x)
            x = self.activation_fn(x)
        return x



class ActorBase(Actor, ABC):
    @classmethod
    def choose_actor(cls, actor_name: str) -> "ActorBase":
        for subclass in cls.__subclasses__():
            if subclass.__name__ == actor_name:
                return subclass
        raise ValueError(f"Unknown actor name: {actor_name}")

    def extract_features(self, x: jnp.ndarray) -> jnp.ndarray:
        if self.features_extractor is not None:
            x = self.features_extractor(self.features_dim, self.activation_fn)(x)
        return x.reshape((x.shape[0], -1))

    @abstractmethod
    def action_head(self, x: jnp.ndarray) -> jnp.ndarray:
        pass

    @abstractmethod
    def action_distribution(self, mean: jnp.ndarray) -> tfd.Distribution:
        pass

    @abstractmethod
    def __call__(self, x: jnp.ndarray) -> tfd.Distribution:
        pass


class Actor1(ActorBase):
    def action_head(self, x: jnp.ndarray) -> jnp.ndarray:
        if self.ortho_init:
            return nn.Dense(self.action_dim,
                            kernel_init=nn.initializers.orthogonal(0.01),
                            bias_init=nn.initializers.zeros)(x)
        return nn.Dense(self.action_dim)(x)


    def action_distribution(self, mean: jnp.ndarray) -> tfd.Distribution:
        log_std = self.param("log_std", constant(self.log_std_init), (self.action_dim,))
        return tfd.MultivariateNormalDiag(loc = mean, scale_diag = jnp.exp(log_std))
        
    @nn.compact
    def __call__(self, x: jnp.ndarray) -> tfd.Distribution:
        x = self.extract_features(x)
        x = MLP(tuple(self.net_arch), self.activation_fn)(x)
        mean = self.action_head(x)
        return self.action_distribution(mean)



class CriticBase(Critic, ABC):
    @classmethod
    def choose_critic(cls, critic_name: str) -> "CriticBase":
        for subclass in cls.__subclasses__():
            if subclass.__name__ == critic_name:
                return subclass
        raise ValueError(f"Unknown critic name: {critic_name}")

    def extract_features(self, x: jnp.ndarray) -> jnp.ndarray:
        if self.features_extractor is not None:
            x = self.features_extractor(self.features_dim, self.activation_fn)(x)
        return x.reshape((x.shape[0], -1))

    @abstractmethod
    def value_head(self, x: jnp.ndarray) -> jnp.ndarray:
        pass

    @abstractmethod
    def __call__(self, x: jnp.ndarray) -> jnp.ndarray:
        pass


class Critic1(CriticBase):
    def value_head(self, x: jnp.ndarray) -> jnp.ndarray:
        return nn.Dense(1)(x)

    @nn.compact
    def __call__(self, x: jnp.ndarray) -> jnp.ndarray:
        x = self.extract_features(x)
        x = MLP(tuple(self.net_arch), self.activation_fn)(x)
        return self.value_head(x)