"""ROS 2 node converting Twist commands into Go2 joint positions."""

from __future__ import annotations

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from .kinematics import GaitGeometry, clamp, gait_joint_positions, stance_joint_positions, InspectionAttitude


DEFAULT_JOINT_NAMES = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]


class Go2CmdVelController(Node):
    def __init__(self) -> None:
        super().__init__("go2_cmdvel_controller")
        # The gait must follow simulated time: Isaac rarely runs at exactly real time.
        self.seconds = (lambda: self.get_clock().now().nanoseconds/1e9) \
            if self.get_parameter('use_sim_time').value else time.monotonic
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("joint_command_topic", "/joint_command")
        self.declare_parameter("publish_rate", 100.0)
        self.declare_parameter("gait_frequency", 2.4)
        self.declare_parameter("duty_factor", 0.55)
        self.declare_parameter("step_height", 0.14)
        self.declare_parameter("stride_gain", 1.35)
        self.declare_parameter("nominal_height", 0.285)
        self.declare_parameter("nominal_lateral", 0.0)
        self.declare_parameter("hip_length", 0.0955)
        self.declare_parameter("thigh_length", 0.213)
        self.declare_parameter("calf_length", 0.213)
        self.declare_parameter("body_half_length", 0.1934)
        self.declare_parameter("body_half_width", 0.0465)
        self.declare_parameter("yaw_half_width", -0.0465)
        self.declare_parameter("max_linear_x", 0.8)
        self.declare_parameter("max_linear_y", 0.4)
        self.declare_parameter("max_angular_z", 1.2)
        self.declare_parameter("command_timeout", 0.5)
        self.declare_parameter("command_filter_tau", 0.15)
        self.declare_parameter("max_joint_speed", 14.0)
        self.declare_parameter("max_command_accel", 2.5)
        self.declare_parameter("max_command_decel", 3.5)
        self.declare_parameter("max_command_angular_accel", 5.0)
        self.declare_parameter("joint_names", DEFAULT_JOINT_NAMES)
        self.declare_parameter("joint_signs", [1.0] * 12)
        self.declare_parameter("joint_offsets", [0.0] * 12)

        self.rate = float(self.get_parameter("publish_rate").value)
        self.frequency = float(self.get_parameter("gait_frequency").value)
        self.duty = float(self.get_parameter("duty_factor").value)
        self.max_linear_x = float(self.get_parameter("max_linear_x").value)
        self.max_linear_y = float(self.get_parameter("max_linear_y").value)
        self.max_angular_z = float(self.get_parameter("max_angular_z").value)
        self.command_timeout = float(self.get_parameter("command_timeout").value)
        self.filter_tau = float(self.get_parameter("command_filter_tau").value)
        self.max_command_accel = float(self.get_parameter("max_command_accel").value)
        self.max_command_decel = float(self.get_parameter("max_command_decel").value)
        self.max_command_angular_accel = float(
            self.get_parameter("max_command_angular_accel").value
        )
        self.max_joint_speed = float(self.get_parameter("max_joint_speed").value)
        if not 0.0 < self.duty < 1.0:
            raise ValueError("duty_factor must be between 0 and 1")
        self.geometry = GaitGeometry(
            hip_length=float(self.get_parameter("hip_length").value),
            thigh_length=float(self.get_parameter("thigh_length").value),
            calf_length=float(self.get_parameter("calf_length").value),
            nominal_height=float(self.get_parameter("nominal_height").value),
            nominal_lateral=float(self.get_parameter("nominal_lateral").value),
            body_half_length=float(self.get_parameter("body_half_length").value),
            body_half_width=float(self.get_parameter("body_half_width").value),
            yaw_half_width=float(self.get_parameter("yaw_half_width").value),
        )
        self.joint_names = list(self.get_parameter("joint_names").value)
        self.signs = [float(v) for v in self.get_parameter("joint_signs").value]
        self.offsets = [float(v) for v in self.get_parameter("joint_offsets").value]
        if not (len(self.joint_names) == len(self.signs) == len(self.offsets) == 12):
            raise ValueError("joint_names, joint_signs and joint_offsets must contain 12 values")

        command_topic = str(self.get_parameter("cmd_vel_topic").value)
        output_topic = str(self.get_parameter("joint_command_topic").value)
        self.publisher = self.create_publisher(JointState, output_topic, 10)
        self.subscription = self.create_subscription(Twist, command_topic, self.on_cmd_vel, 10)
        self.timer = self.create_timer(1.0 / self.rate, self.update)

        now = self.seconds()
        self.last_update = now
        self.last_command = -math.inf
        self.phase = 0.0
        self.target = [0.0, 0.0, 0.0]
        self.filtered = [0.0, 0.0, 0.0]
        self.previous_positions: list[float] | None = None
        self.posture_target = [0.0, 0.0]
        self.posture = [0.0, 0.0]
        self.posture_time = -math.inf
        self.attitude_time = -math.inf
        self.attitude = [0.0, 0.0]
        self.posture_enabled = False
        self.yaw_target = self.yaw_correction = self.yaw_integral = 0.0
        self.yaw_origin = None
        self.measured_yaw = 0.0
        self.yaw_time = -math.inf
        self.create_subscription(Float64, '/nico/body_yaw', self.on_body_yaw, 10)
        self.attitude_controller = InspectionAttitude()
        self.create_subscription(Vector3, '/nico/body_attitude', self.on_attitude, 10)
        self.create_subscription(Vector3, '/nico/body_posture', self.on_posture, 10)
        self.last_command_log = 0.0
        self.get_logger().info(f"Listening on {command_topic}; publishing JointState on {output_topic}")

    def on_cmd_vel(self, msg: Twist) -> None:
        self.target = [
            clamp(msg.linear.x, -self.max_linear_x, self.max_linear_x),
            clamp(msg.linear.y, -self.max_linear_y, self.max_linear_y),
            clamp(msg.angular.z, -self.max_angular_z, self.max_angular_z),
        ]
        self.last_command = self.seconds()

    def on_posture(self, msg: Vector3) -> None:
        if not all(math.isfinite(v) for v in (msg.x, msg.y)):
            return
        # Simulation-only inspection stance, no translation or yaw through this topic.
        self.posture_target = [clamp(msg.x, -0.10, 0.10), clamp(msg.y, -0.12, 0.12)]
        self.posture_time = self.seconds()
        self.posture_enabled = msg.z > 0.5

    def on_attitude(self, msg: Vector3) -> None:
        if all(math.isfinite(v) for v in (msg.x, msg.y)):
            self.attitude = [msg.x, msg.y]
            self.attitude_time = self.seconds()
            self.measured_yaw = msg.z

    def on_body_yaw(self, msg: Float64) -> None:
        if math.isfinite(msg.data):
            self.yaw_target = clamp(msg.data, -0.12, 0.12)
            self.yaw_time = self.seconds()

    def update(self) -> None:
        now = self.seconds()
        dt = clamp(now - self.last_update, 0.0, 0.1)
        self.last_update = now
        timed_out = now - self.last_command > self.command_timeout
        if timed_out:
            self.target = [0.0, 0.0, 0.0]

        tau = max(self.filter_tau, 1e-4)
        alpha = 1.0 - math.exp(-dt / tau)
        filtered = [v + alpha * (target - v) for v, target in zip(self.filtered, self.target)]

        # Limit acceleration independently of the low-pass filter. This avoids
        # sudden gait changes when Nav2 changes direction or resumes a command.
        limits = (
            self.max_command_decel if timed_out else self.max_command_accel,
            self.max_command_decel if timed_out else self.max_command_accel,
            self.max_command_angular_accel,
        )
        self.filtered = [
            value + clamp(new_value - value, -limit * dt, limit * dt)
            for value, new_value, limit in zip(self.filtered, filtered, limits)
        ]
        moving = any(abs(v) > 0.01 for v in self.filtered)
        if moving:
            self.phase = (self.phase + self.frequency * dt) % 1.0
        else:
            self.phase = 0.0

        # Always converge to the same symmetric stance at zero velocity.
        # With no swing height, phase no longer affects any leg position.
        active_step_height = (
            float(self.get_parameter("step_height").value) if moving else 0.0
        )

        raw = gait_joint_positions(
            self.phase,
            *self.filtered,
            self.frequency,
            float(self.get_parameter("duty_factor").value),
            active_step_height,
            float(self.get_parameter("stride_gain").value),
            self.geometry,
        )
        enabled = (self.posture_enabled and not moving and now-self.posture_time < 0.5
                   and now-self.attitude_time < 0.3)
        self.posture = self.attitude_controller.update(
            self.posture_target, self.attitude, enabled, dt)
        desired_yaw = 0.0
        if enabled and now-self.yaw_time < 0.3:
            if self.yaw_origin is None:
                self.yaw_origin = self.measured_yaw
            error = math.atan2(math.sin(self.yaw_origin+self.yaw_target-self.measured_yaw),
                               math.cos(self.yaw_origin+self.yaw_target-self.measured_yaw))
            # Static torsion is corrective, not a sustained turning gait.
            # Avoid integral wind-up when floor friction prevents rotation.
            desired_yaw = clamp(self.yaw_target + 0.8*error, -0.12, 0.12)
        else:
            self.yaw_origin = None
            self.yaw_integral = 0.0
        self.yaw_correction += clamp(desired_yaw-self.yaw_correction, -0.10*dt, 0.10*dt)
        if not moving or any(abs(v) > 0.001 for v in self.posture) or abs(self.yaw_correction) > 0.001:
            # Resume stepping only after returning to the neutral stance.
            raw = stance_joint_positions(*self.posture, self.geometry, yaw=self.yaw_correction)
        desired = [s * q + o for q, s, o in zip(raw, self.signs, self.offsets)]
        if self.previous_positions is not None:
            max_delta = self.max_joint_speed * dt
            desired = [old + clamp(new - old, -max_delta, max_delta)
                       for old, new in zip(self.previous_positions, desired)]
        self.previous_positions = desired

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = desired
        self.publisher.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Go2CmdVelController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
