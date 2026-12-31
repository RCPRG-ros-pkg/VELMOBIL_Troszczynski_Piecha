from abc import ABC, abstractmethod
from typing import Callable
import jax.numpy as jnp
import flax.linen as nn


class FeatureExtractor(nn.Module, ABC):
    features_dim: int = 256
    activation_fn: Callable[[jnp.ndarray], jnp.ndarray] = nn.relu

    @classmethod
    def choose_feature_extractor(cls, feature_extractor_name: str) -> "FeatureExtractor":
        for subclass in cls.__subclasses__():
            if subclass.__name__ == feature_extractor_name:
                return subclass
        raise ValueError(f"Unknown feature extractor name: {feature_extractor_name}")

    @abstractmethod
    def split_observation(self, x: jnp.ndarray) -> tuple[jnp.ndarray, jnp.ndarray]:
        pass

    @abstractmethod
    def lidar_encoder(self, lidar: jnp.ndarray) -> jnp.ndarray:
        pass

    @abstractmethod
    def __call__(self, x: jnp.ndarray) -> jnp.ndarray:
        pass


class FeatureExtractor1(FeatureExtractor):
    frames_number = 3
    beams_number = 90
    conv_channels = (32, 32)
    conv_kernels = (5, 3)
    conv_strides = (2, 2)
    padding = "CIRCULAR"

    def split_observation(self, x: jnp.ndarray) -> tuple[jnp.ndarray, jnp.ndarray]:
        lidar_number = self.frames_number * self.beams_number
        lidar = x[:, :lidar_number].reshape((x.shape[0], self.frames_number, self.beams_number))
        lidar = jnp.swapaxes(lidar, 1, 2)
        scalars = x[:, lidar_number:]
        return lidar, scalars

    def lidar_encoder(self, lidar: jnp.ndarray) -> jnp.ndarray:
        h = lidar
        for channels, kernel, stride in zip(self.conv_channels, self.conv_kernels, self.conv_strides):
            h = nn.Conv(channels, kernel_size=(kernel,), strides=(stride,), padding=self.padding)(h)
            h = nn.relu(h)
        h = h.reshape((h.shape[0], -1))
        h = nn.Dense(self.features_dim)(h)
        return nn.relu(h)

    @nn.compact
    def __call__(self, x: jnp.ndarray) -> jnp.ndarray:
        lidar, scalars = self.split_observation(x)
        lidar_features = self.lidar_encoder(lidar)
        return jnp.concatenate([lidar_features, scalars], axis = -1)