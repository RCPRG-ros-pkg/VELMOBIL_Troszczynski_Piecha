#!/usr/bin/env python3
from __future__ import annotations
import numpy as np
import threading
import time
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
        self.latest_stamp = 0.0
        self.reference_stamp = 0.0
        self.aquired_stamp = 0.0
        self.min_stamp = 0.0
        self.timestamp_difference = timestamp_difference
        self.acquired_ = False
        self.global_data_acquisitor = global_data_acquisitor 
        self.acquisition_lock = threading.Lock()
    def release(self):
        with self.acquisition_lock:
            self.robot_state_data_ = {}
            self.acquired_ = False

    def mark_step_start(self):
        with self.acquisition_lock:
            self.reference_stamp = self.latest_stamp

    #   Earlier was zero_last_acquired_timestamp but this function clear lidar scans 
    def reset_history(self):
        pass

    def get_acquired(self):
        return self.acquired_
    def get_robot_state_data(self):
        return self.robot_state_data_
    
    def observe(self, data, stamp: float):
        pass

    def acquire_data(self, data):
        with self.acquisition_lock:
            current_timestamp = data.header.stamp.sec + data.header.stamp.nanosec * 1.0e-9
            self.latest_stamp = current_timestamp
            self.observe(data, current_timestamp)
            if self.acquired_ or not self.open_for_data_ or current_timestamp <= self.min_stamp:
                return
            if self.timestamp_difference is not None:
                if current_timestamp - self.reference_stamp <= self.timestamp_difference:
                    return
            self.aquired_stamp = current_timestamp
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
        self.range_max = 5.0
        self.range_min = 0.06
        self.min_pool = MinPooling(360, 90)
        self.ipaprecn = IPAPRecN(beta=0.0)
        self.processed_ranges = None
        self.previous_processed_ranges = None
        self.three_frames_processed_ranges = deque(maxlen = 3)
        self.collision_ranges = None
        self.lidar_teleport_margin = 0.03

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

    def reset_history(self):
        self.previous_processed_ranges = None
        self.three_frames_processed_ranges.clear()

    def convert_acquired_data(self, data: LaserScan):
        if self.collision_ranges is None:
            self.collision_ranges = self.build_collision_ranges(data)
        lidar_data = {}
        lidar_data["raw_ranges"] = np.nan_to_num(np.array(data.ranges), nan=self.range_max, posinf=self.range_max, neginf=self.range_min)
        ranges_clipped = np.clip(lidar_data["raw_ranges"], self.range_min, self.range_max)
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
        self.current_goal = None
        self.teleport_position_tolerance = 0.3
        self.history = deque(maxlen = 200)

    def observe(self, data: Odometry, stamp: float):
        position = data.pose.pose.position
        self.history.append((stamp, position.x, position.y))

    def find_teleport_stamp(self, start_position):
        with self.acquisition_lock:
            history = list(self.history)
        teleport_stamp = None
        for stamp, x, y in reversed(history):
            if np.hypot(x - start_position[0], y - start_position[1]) > self.teleport_position_tolerance:
                break
            teleport_stamp = stamp
        return teleport_stamp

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

class RobotStateDataManager:
    def __init__(self, agent_node : Node, lidar_timestamp_difference : float = None, odom_timestamp_difference : float = None):
        self.agent_node = agent_node
        self.state_data_list : list[RobotStateData] = []
        self.state_data_lock = threading.Lock()
        self.max_state_stamp_difference = 0.15
        self.initialize_state_data(lidar_timestamp_difference, odom_timestamp_difference)

    def open_for_data(self):
        with self.state_data_lock:
            for sd in self.state_data_list:
                sd.open_for_data_ = True
                sd.release()
                sd.mark_step_start()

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
                sd.mark_step_start()

    # Earlier was zero_last_acquired_timestamp but this function clear lidar scans history 
    def reset_history_all(self):
        with self.state_data_lock:
            for sd in self.state_data_list:
                sd.reset_history()
    
    def reject_data_before_reset(self, start_position, timeout : float = 0.5) -> bool:
        self.lidar_state_data.min_stamp = 0.0
        self.odom_state_data.min_stamp = 0.0
        deadline = time.monotonic() + timeout
        while True:
            stamp = self.odom_state_data.find_teleport_stamp(start_position)
            if stamp is not None:
                break
            if time.monotonic() > deadline:
                return False
            time.sleep(0.01)
        self.odom_state_data.min_stamp = stamp - 0.001
        self.lidar_state_data.min_stamp = stamp + self.lidar_state_data.lidar_teleport_margin
        return True

    def acquired(self):
        with self.state_data_lock:
            if not all(sd.get_acquired() for sd in self.state_data_list):
                return
            lidar_stamp = self.lidar_state_data.aquired_stamp
            odom_stamp = self.odom_state_data.aquired_stamp
            if abs(lidar_stamp - odom_stamp) > self.max_state_stamp_difference:
                if lidar_stamp < odom_stamp:
                    self.lidar_state_data.reset_history()
                    self.lidar_state_data.release()
                else:
                    self.odom_state_data.release()
                return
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