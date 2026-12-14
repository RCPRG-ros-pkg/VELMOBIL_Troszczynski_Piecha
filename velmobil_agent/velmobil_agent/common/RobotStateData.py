#!/usr/bin/env python3
from __future__ import annotations
import numpy as np
import rclpy
import threading
from rclpy.node import Node
from collections import deque
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from velmobil_agent.common.preprocessing import MinPooling, IPAPRecN


"""
Robot States Representations (LiDAR + Odometry)
+ Every state information source is encapsulated and preprocessed by RobotStateData unit
+ wait for robot state input -> preprocess -> 'acquire' -> let know RobotStateDataManager -> It encapsulates acquired data and forwards to DRL model
"""

# STEP mode is activated if timestamp_difference is passed

class RobotStateData:
    def __init__(self, global_data_acquisitor : RobotStateDataManager, timestamp_difference : float = None):
        self.robot_state_data_ = {}
        self.open_for_data_ = False
        self.last_acquired_timestamp = 0.0
        self.timestamp_difference = timestamp_difference
        self.acquired_ = False
        self.global_data_acquisitor = global_data_acquisitor 
        self.acquisition_lock = threading.Lock()
    def release(self):
        with self.acquisition_lock:
            self.robot_state_data_ = {}
            self.acquired_ = False

    def zero_last_acquired_timestamp(self):
        self.last_acquired_timestamp = 0.0

    def get_acquired(self):
        return self.acquired_
    def get_robot_state_data(self):
        return self.robot_state_data_
    
    def acquire_data(self, data):
        with self.acquisition_lock:
            if self.acquired_ or not self.open_for_data_:
                return
            if self.timestamp_difference is not None:
                current_timestamp = data.header.stamp.sec + data.header.stamp.nanosec * 1.0e-9
                # print(f"{type(data).__name__} CHECK TIMESTAMP: {(current_timestamp - self.last_acquired_timestamp):.3f}")
                if not ((current_timestamp - self.last_acquired_timestamp) > self.timestamp_difference):
                    return
                self.last_acquired_timestamp = current_timestamp
                # print(f"{type(data).__name__} GOT GOOD DATA!")
            self.acquired_ = True
            self.robot_state_data_ : dict = self.convert_acquired_data(data)
        self.global_data_acquisitor.acquired()

    def convert_acquired_data(self, data):
        return {}


def footprint_ranges(n_beams: int, angle_min: float, angle_increment: float, front: float, back: float, half_width: float, margin: float) -> np.ndarray:
    angles = angle_min + np.arange(n_beams) * angle_increment
    cos, sin = np.cos(angles), np.sin(angles)
    with np.errstate(divide = "ignore"):
        dx = np.where(cos > 0, front / cos, np.where(cos < 0, -back / cos, np.inf))
        dy = np.where(sin != 0, half_width / np.abs(sin), np.inf)
    return np.minimum(dx, dy) + margin


class LidarStateData(RobotStateData):
    def __init__(self, global_data_acquisitor : RobotStateDataManager, timestamp_difference : float = None):
        super().__init__(global_data_acquisitor, timestamp_difference)
        self.range_max = 8.0
        self.range_min = 0.06
        self.min_pool = MinPooling(360, 90)
        self.ipaprecn = IPAPRecN(beta=0.0)
        self.processed_ranges = None
        self.previous_processed_ranges = None
        self.three_frames_processed_ranges = deque(maxlen = 3)
        self.collision_ranges = None

    @staticmethod
    def get_param(node, name, default):
        return float(node.get_parameter(name).value) if node.has_parameter(name) else default

    def build_collision_ranges(self, data: LaserScan) -> np.ndarray:
        agent_node = self.global_data_acquisitor.agent_node
        ranges = footprint_ranges(
            n_beams = len(data.ranges),
            angle_min = data.angle_min,
            angle_increment = data.angle_increment,
            front = self.get_param(agent_node, "robot_front", 0.6),
            back = self.get_param(agent_node, "robot_back", 0.4),
            half_width = self.get_param(agent_node, "robot_half_width", 0.38),
            margin = self.get_param(agent_node, "collision_margin", 0.1),
        )
        return ranges

    def zero_last_acquired_timestamp(self):
        self.last_acquired_timestamp = 0.0
        self.previous_processed_ranges = None
        self.three_frames_processed_ranges.clear()

    def convert_acquired_data(self, data: LaserScan):
        if self.collision_ranges is None:
            self.collision_ranges = self.build_collision_ranges(data)
        lidar_data = {}
        lidar_data["raw_ranges"] = np.nan_to_num(np.array(data.ranges), nan=self.range_max, posinf=self.range_max, neginf=self.range_min)
        ranges_clipped = np.clip(lidar_data["raw_ranges"], self.range_min, self.range_max)
        lidar_data["lin_norm_ranges"] = (ranges_clipped - self.range_min) / (self.range_max - self.range_min)
        self.processed_ranges = self.ipaprecn.process(self.min_pool.process(ranges_clipped)) # IPAPRecN + MinPooling
        lidar_data["processed_ranges"] = self.processed_ranges
        if not self.three_frames_processed_ranges:
            self.three_frames_processed_ranges.extend(self.processed_ranges.copy() for _ in range(3))
        else:
            self.three_frames_processed_ranges.append(self.processed_ranges.copy())
        lidar_data["three_last_frames_processed_ranges"] = np.concatenate(self.three_frames_processed_ranges)
        lidar_data["previous_processed_ranges"] = self.previous_processed_ranges if self.previous_processed_ranges is not None else self.processed_ranges
        # Difference must be computed BEFORE previous_processed_ranges is overwritten with the current scan
        lidar_data["difference_processed_ranges"] = self.processed_ranges - lidar_data["previous_processed_ranges"]
        self.previous_processed_ranges = self.processed_ranges.copy()
        lidar_data["collision_ranges"] = self.collision_ranges
        return lidar_data



class OdomStateData(RobotStateData):
    def __init__(self, global_data_acquisitor : RobotStateDataManager, timestamp_difference : float = None):
        super().__init__(global_data_acquisitor, timestamp_difference)
        self.collect_start_point = False

    def set_current_goal(self, goal: np.ndarray):
        self.current_goal = goal
        self.collect_start_point = True
    
    def convert_acquired_data(self, data: Odometry):
        odom_data = {}
        quaternion = data.pose.pose.orientation
        yaw = np.arctan2(2.0*(quaternion.w*quaternion.z + quaternion.x*quaternion.y), 1.0 - 2.0*(quaternion.y*quaternion.y + quaternion.z*quaternion.z))
        odom_data["current_pose"] = np.array([data.pose.pose.position.x, data.pose.pose.position.y, yaw])
        odom_data["current_velocity"] = np.array([data.twist.twist.linear.x, data.twist.twist.linear.y, data.twist.twist.angular.z])
        odom_data["current_distance"] = np.linalg.norm(self.current_goal[:2] - odom_data["current_pose"][:2])
        if self.collect_start_point:
            self.max_distance = odom_data["current_distance"]
            self.collect_start_point = False
        relative_goal_pose = np.array([self.current_goal[0] - odom_data["current_pose"][0], self.current_goal[1] - odom_data["current_pose"][1]])
        bearing_raw = np.arctan2(relative_goal_pose[1], relative_goal_pose[0]) - yaw
        odom_data["bearing"] = np.arctan2(np.sin(bearing_raw), np.cos(bearing_raw)) # Right now bearing is linearly normalized. Maybe it should be nonlinear...
        odom_data["normalized_distance"] = np.concatenate([np.array([odom_data["current_distance"] / self.max_distance, odom_data["bearing"] / np.pi]), odom_data["current_velocity"] / np.array([0.7, 0.7, 0.7])]) # normalized
        return odom_data



"""
Robot State Data Manager
+ Waits for data from all RobotStateData units
+ When all data is acquired, it pushes data further into pipeline (training or inference)
"""

## Brakuje jeszcze przekazywania Goal do OdomStateData, oraz jakiegoś mechanizmu informowania czy wgl zbierać dane czy nie (bo np. epizod nie ruszył)
class RobotStateDataManager:
    def __init__(self, agent_node : Node, lidar_timestamp_difference : float = None, odom_timestamp_difference : float = None):
        self.agent_node = agent_node
        self.state_data_list : list[RobotStateData] = []
        self.state_data_lock = threading.Lock()
        self.initialize_state_data(lidar_timestamp_difference, odom_timestamp_difference)

    def open_for_data(self):
        with self.state_data_lock:
            for sd in self.state_data_list:
                sd.open_for_data_ = True
                sd.release()

    def close_for_data(self):
        with self.state_data_lock:
            for sd in self.state_data_list:
                sd.open_for_data_ = False
                sd.release()
    
    def initialize_state_data(self, lidar_timestamp_difference, odom_timestamp_difference):
        self.lidar_state_data = LidarStateData(self, lidar_timestamp_difference)
        self.odom_state_data = OdomStateData(self, odom_timestamp_difference)
        self.state_data_list.append(self.lidar_state_data)
        self.state_data_list.append(self.odom_state_data)

    def release_all(self):
        with self.state_data_lock:
            for sd in self.state_data_list:
                sd.release()

    def zero_last_acquired_timestamp_all(self):
        with self.state_data_lock:
            for sd in self.state_data_list:
                sd.zero_last_acquired_timestamp()
    
    def acquired(self):
        with self.state_data_lock:
            if all(sd.get_acquired() for sd in self.state_data_list):
                concatenated_data : dict = {
                    "lidar" : self.lidar_state_data.get_robot_state_data(),
                    "odom" : self.odom_state_data.get_robot_state_data()
                }
                self.agent_node.predict_action(concatenated_data)


class RobotActionDataManager:
    def __init__(self, agent_node: Node, speed_cap_linear: float = 0.2, speed_cap_angular: float = 0.2):
        self.agent_node = agent_node
        self.speed_cap_linear = speed_cap_linear
        self.speed_cap_angular = speed_cap_angular

    def send_action_data(self, action_data):
        msg = Twist()
        msg.linear.x = np.clip(float(action_data[0]), -self.speed_cap_linear, self.speed_cap_linear)
        msg.linear.y = np.clip(float(action_data[1]), -self.speed_cap_linear, self.speed_cap_linear)
        msg.angular.z = np.clip(float(action_data[2]), -self.speed_cap_angular, self.speed_cap_angular)
        self.agent_node.cmd_vel_pub.publish(msg) 