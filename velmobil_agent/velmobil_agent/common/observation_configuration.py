from abc import ABC, abstractmethod
import numpy as np


class ObservationConfiguration(ABC):
    @abstractmethod
    def __call__(self, observation_data : dict):
        pass

    @classmethod
    def choose_observation_configuration(cls, oc_name: str) -> "ObservationConfiguration":
        for subclass in cls.__subclasses__():
            if subclass.__name__ == oc_name:
                return subclass()
        raise ValueError(f"Unknown observation configuration name: {oc_name}")



class LidarOdomOnly(ObservationConfiguration):
    def __init__(self):
        super().__init__()
        self.input_size = 95  # 90(processed-lidar) + 5(norm-distance,norm-bearing,vx,vy,omega)

    def __call__(self, observation_data : dict):
        return np.concatenate([observation_data["lidar"]["processed_ranges"], observation_data["odom"]["normalized_distance"]])


class LidarLidaroldOdom(ObservationConfiguration):
    def __init__(self):
        super().__init__()
        self.input_size = 185 # 90(processed-lidar) + 90(previous-processed-lidar) + 5(norm-distance,norm-bearing,vx,vy,omega)

    def __call__(self, observation_data : dict):
        return np.concatenate([observation_data["lidar"]["processed_ranges"], observation_data["lidar"]["difference_processed_ranges"], observation_data["odom"]["normalized_distance"]])


class ThreeLastFramesLidarOdom(ObservationConfiguration):
    def __init__(self):
        super().__init__()
        self.input_size = 275 # 90(processed-lidar - k - 2) + 90(processed-lidar k - 1) + 90(processed-lidar k) + 5(norm-distance,norm-bearing,vx,vy,omega)
    
    def __call__(self, observation_data : dict):
        return np.concatenate([observation_data["lidar"]["three_last_frames_processed_ranges"], observation_data["odom"]["normalized_distance"]])