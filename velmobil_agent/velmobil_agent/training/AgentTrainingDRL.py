#!/usr/bin/env python3
import os
from datetime import datetime
import numpy as np
# import rclpy
import threading
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from velmobil_agent.common.RobotStateData import RobotStateDataManager, RobotActionDataManager
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import gymnasium as gym
from gymnasium.spaces import Box
from ros_gz_interfaces.srv import ControlWorld
from velmobil_interfaces.srv import StageModification
from std_srvs.srv import Trigger
from velmobil_agent.utils.logs_creators import save_training_episode, record_outcome_elapsed_time_while_training
from velmobil_agent.training.reward_function import TrainingSignals, RewardFunction
from velmobil_agent.common.observation_configuration import ObservationConfiguration

"""
Agent Training DRL
+ Wraps Ignition+ROS with gymnasium.Env interface
+ Gets Sensor Data from RobotActionDataManager
    - Implements reset(), step()
+ Implements Reward function
"""
WORLD_CONTROL_MULTI_STEP = 11
SIMULATION_STEP_TIME = 0.01 # should be same as max_step_size in velmobil_arena.sdf file

"""
Now, a message is accepted only if its stamp is more than
timestamp_difference seconds newer than the newest message received before the step
(previously - newer than the last accepted one), so it comes from the current step.
These are not sensor periods.
"""
LIDAR_TIMESTAMP_DIFFERENCE = 0.03
ODOM_TIMESTAMP_DIFFERENCE = 0.05


TIME = datetime.now().strftime('%d%m%Y_%H%M')


class AgentTrainingDRL(Node, gym.Env):
    def __init__(self, training_save_path: str = None):
        Node.__init__(self, "agent_training_drl_node", automatically_declare_parameters_from_overrides=True)
        gym.Env.__init__(self)


        self.training_save_path = os.path.join(training_save_path, f"{self.get_parameter('algorithm_name').value}_{TIME}.csv") if training_save_path else None
        self.stage = ""
        self.training_results = []
        self.episode_outcome = "unknown"
        self.episode_time = 0.0
        self.episode_reward = 0.0
        self.steps_this_episode = 0
        self.total_episodes = 0
        # self.episode_rewards = []

        # TEMP!!
        self.start_position = np.array([0.0, 0.0])
        self.goal_position = np.array([5.0, 0.0])
        self.goal_tolerance = 1.0
        self.previous_action_vector = np.array([0.0, 0.0, 0.0])

        self.new_data_event = threading.Event()
        self.stepped_event = threading.Event()
        self.reset_simulation_event = threading.Event()

        self.reward_function = RewardFunction.choose_rf(self.get_parameter("reward_function_class_name").value)
        self.max_steps_per_episode = self.get_parameter('max_steps_per_episode').value
        self.stage_shift_episodes : list[int] = self.get_parameter('stage_shift_episodes').value
        self.quick_reroll_episode_rate = self.get_parameter('quick_reroll_episode_rate').value
        self.hard_reroll_episode_rate = self.get_parameter('hard_reroll_episode_rate').value


        self.observation_constructor = ObservationConfiguration.choose_observation_configuration(self.get_parameter("observation_configuration_class_name").value)
        self.initialize_action_utils()
        self.initialize_state_utils()

        self.simulation_step_client = self.create_client(ControlWorld, '/world/velmobil_arena/control')
        self.quick_reset_simulation_client = self.create_client(Trigger, '/quick_reset_simulation')
        self.hard_reset_simulation_client = self.create_client(StageModification, '/hard_reset_simulation')



    def initialize_action_utils(self):
        self.robot_action_data_manager = RobotActionDataManager(self,speed_cap_linear=self.get_parameter("linear_speed_cap").value, speed_cap_angular=self.get_parameter("angular_speed_cap").value)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 1)

        self.action_space = Box(low=np.array([-1.0, -1.0, -1.0]),
                                high=np.array([1.0, 1.0, 1.0]),
                                dtype=np.float32)

    def initialize_state_utils(self):
        self.robot_state_data_manager = RobotStateDataManager(self, lidar_timestamp_difference=LIDAR_TIMESTAMP_DIFFERENCE, odom_timestamp_difference=ODOM_TIMESTAMP_DIFFERENCE)
        self.lidar_sub = self.create_subscription(LaserScan, "/lidar_fusion", self.robot_state_data_manager.lidar_state_data.acquire_data, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, "/model/velmobil/odometry_with_covariance", self.robot_state_data_manager.odom_state_data.acquire_data, 10)
        self.robot_state_data_manager.odom_state_data.set_current_goal(self.goal_position)   ### TEMP!!!
        self.observation_space = Box(low=-np.inf, high=np.inf, shape=(self.observation_constructor.input_size,), dtype=np.float32)

    def predict_action(self, data):
        self.latest_full_state = data
        self.latest_state = self.observation_constructor(self.latest_full_state).astype(np.float32)
        self.new_data_event.set()

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)

        self.steps_this_episode = 0
        self.robot_state_data_manager.close_for_data()
        self.cmd_vel_pub.publish(Twist())

        self.stepped_event.clear()
        self.new_data_event.clear()

        self.reset_simulation_event.clear()
        if self.total_episodes == self.stage_shift_episodes[0]:
            self.stage_shift_episodes.append(self.stage_shift_episodes.pop(0))
            self.get_logger().info("[Reset] Stage Up")
            self.hard_reset_simulation(stage_up=True)
        elif (self.total_episodes % self.hard_reroll_episode_rate) == 0:
            self.get_logger().info("[Reset] Stage Reroll")
            self.hard_reset_simulation(stage_reroll=True)
        elif (self.total_episodes % self.quick_reroll_episode_rate) == 0:
            self.get_logger().info("[Reset] New Start & Goal")
            self.hard_reset_simulation(start_goal_reroll=True)
        else:    
            self.quick_reset_simulation()

        if not self.reset_simulation_event.wait(timeout=10.0):
            self.get_logger().warn("[Reset] Timeout waiting for simulation step!")
        self.total_episodes += 1

        self.robot_state_data_manager.reset_history_all()
        if not self.robot_state_data_manager.reject_data_before_reset(self.start_position):
            self.get_logger().warn("[Reset] Teleport not found in odometry - stamp filter disabled")
        self.robot_state_data_manager.open_for_data()

        self.step_simulation()
        if not self.stepped_event.wait(timeout=6.0):
            self.get_logger().warn(f"[Reset] Timeout waiting for simulation step!")
        if not self.new_data_event.wait(timeout=6.0):
            self.get_logger().warn("[Reset] No new state data - using previous observation")

        observation = self.latest_state
        self.previous_normalized_goal_distance = self.latest_full_state["odom"]["normalized_distance"][0]
        return observation, {}



    def step(self, action):
        # 1. Publish action
        self.steps_this_episode += 1
        self.current_action_vector = np.asarray(action, dtype=np.float64)
        self.robot_action_data_manager.send_action_data(action)

        # 2. Release data manager, so it can wait for new state data
        self.new_data_event.clear()
        self.robot_state_data_manager.release_all()

        # 3. Step simulation and pause it
        self.stepped_event.clear()
        self.step_simulation()
        if not self.stepped_event.wait(timeout=6.0):
            self.get_logger().warn("[Step] Timeout waiting for simulation step!")
            self.save_episode("step_timeout")
            observation = self.latest_state
            return observation, 0.0, False, True, {"timeout": True}

        # 4. Wait for data collected after stepping simulation
        if not self.new_data_event.wait(timeout=6.0):
            self.get_logger().warn("[Step] Timeout waiting for new state data!")
            self.save_episode("step_timeout")
            observation = self.latest_state
            return observation, 0.0, False, True, {"timeout": True}
        
        observation = self.latest_state
        reward, terminated, truncated, info = self.compute_step_result()

        return observation, reward, terminated, truncated, info

    def save_episode(self, outcome: str):
        elapsed = self.steps_this_episode * WORLD_CONTROL_MULTI_STEP * SIMULATION_STEP_TIME
        record_outcome_elapsed_time_while_training(self, outcome, elapsed)
        save_training_episode(self.stage, self, self.training_results, self.training_save_path)

    def quick_reset_simulation(self):
        self.robot_state_data_manager.odom_state_data.set_current_goal(self.goal_position)
        self.previous_normalized_goal_distance = 1.0
        self.previous_action_vector = np.array([0.0, 0.0, 0.0])
        self.episode_reward = 0.0
        future = self.quick_reset_simulation_client.call_async(Trigger.Request())
        future.add_done_callback(self.quick_reset_simulation_callback)

    def quick_reset_simulation_callback(self, future):
        result : Trigger.Response = future.result()
        if result.success:
            self.get_logger().info(f"{result.message}")
            self.reset_simulation_event.set()
        else:
            self.get_logger().error(f"Couldn't reset the simulation: {result.message if result else 'no response'}")

    def hard_reset_simulation(self, stage_reroll: bool = False, start_goal_reroll: bool = False, stage_up: bool = False):
        self.previous_normalized_goal_distance = 1.0
        self.previous_action_vector = np.array([0.0, 0.0, 0.0])
        self.episode_reward = 0.0
        req = StageModification.Request()
        if start_goal_reroll:
            req.change_start_goal = True
        elif stage_reroll:
            req.change_stage = StageModification.Request.STAGE_REROLL
        elif stage_up:
            req.change_stage = StageModification.Request.STAGE_UP
        future = self.hard_reset_simulation_client.call_async(req)
        future.add_done_callback(self.hard_reset_simulation_callback)

    def hard_reset_simulation_callback(self, future):
        result : StageModification.Response = future.result()
        if result.success:
            self.get_logger().info(f"{result.message}")
            self.stage = result.stage
            self.start_position = [result.initial_pos_x, result.initial_pos_y]
            self.goal_position = [result.goal_pos_x, result.goal_pos_y]
            self.goal_tolerance = result.goal_tolerance
            self.robot_state_data_manager.odom_state_data.set_current_goal(self.goal_position)
        self.reset_simulation_event.set()


    def step_simulation(self):
        req = ControlWorld.Request()
        req.world_control.pause = True
        req.world_control.multi_step = WORLD_CONTROL_MULTI_STEP
        future = self.simulation_step_client.call_async(req)
        future.add_done_callback(self.step_simulation_callback)

    def step_simulation_callback(self, future):
        result = future.result()
        if result.success:
            self.stepped_event.set()
        else:
            self.get_logger().error("Failed to step simulation!")
        

    def compute_step_result(self):
        training_signals = TrainingSignals(
            raw_lidar=self.latest_full_state["lidar"]["raw_ranges"],
            previous_processed_ranges=self.latest_full_state["lidar"]["previous_processed_ranges"],
            processed_ranges=self.latest_full_state["lidar"]["processed_ranges"],
            difference_processed_ranges=self.latest_full_state["lidar"]["difference_processed_ranges"],
            goal_distance=self.latest_full_state["odom"]["current_distance"],
            normalized_goal_distance=self.latest_full_state["odom"]["normalized_distance"][0],
            normalized_bearing=self.latest_full_state["odom"]["normalized_distance"][1],
            angular_velocity=self.latest_full_state["odom"]["current_velocity"][2],
            previous_normalized_goal_distance=self.previous_normalized_goal_distance,
            current_action_vector=self.current_action_vector,
            previous_action_vector=self.previous_action_vector
        )

        reward, collided, reached_goal = self.reward_function(training_signals, self.latest_full_state["lidar"]["collision_ranges"], self.goal_tolerance)

        terminated = collided or reached_goal
        truncated = self.steps_this_episode >= self.max_steps_per_episode

        self.episode_reward += reward
        self.previous_normalized_goal_distance = training_signals.normalized_goal_distance
        self.previous_action_vector = training_signals.current_action_vector
        if terminated or truncated:
            self.save_episode("reached" if reached_goal else "collision" if collided else "timeout")
            self.get_logger().info(f"Episode {self.total_episodes} ended. Steps: {self.steps_this_episode}, Collided: {collided}, Reached Goal: {reached_goal}, Distance to Goal: {training_signals.goal_distance:.2f}, Episode Reward: {self.episode_reward:.2f}")

        info = {"collided": collided, "reached_goal": reached_goal}
        return reward, terminated, truncated, info
