"""Dependency-free gait generation and inverse kinematics for a Go2 leg."""

from __future__ import annotations

import math
from dataclasses import dataclass


LEG_ORDER = ("FL", "FR", "RL", "RR")
PHASE_OFFSET = {"FL": 0.0, "FR": 0.5, "RL": 0.5, "RR": 0.0}
SIDE = {"FL": 1.0, "FR": -1.0, "RL": 1.0, "RR": -1.0}
BODY_X = {"FL": 1.0, "FR": 1.0, "RL": -1.0, "RR": -1.0}


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass(frozen=True)
class GaitGeometry:
    hip_length: float = 0.0955
    thigh_length: float = 0.213
    calf_length: float = 0.213
    nominal_height: float = 0.285
    nominal_lateral: float = 0.0
    body_half_length: float = 0.1934
    body_half_width: float = 0.0465
    # Distance from the body axis to the feet when turning: body_half_width + hip_length = 0.142 in the Go2.
    # The default has the wrong sign (left and right feet work against the turn) on purpose: the Isaac
    # calibration was made with it. Use 0.142 after calibrating again there.
    yaw_half_width: float = -0.0465


def foot_target(
    leg: str,
    phase: float,
    vx: float,
    vy: float,
    wz: float,
    frequency: float,
    duty_factor: float,
    step_height: float,
    stride_gain: float,
    geometry: GaitGeometry,
) -> tuple[float, float, float]:
    """Return a foot target (forward, outward, up) relative to its hip.

    During stance the foot travels against the requested body velocity. During
    swing it returns to the front following a smooth cycloidal-like arc.
    """
    side = SIDE[leg]
    hip_x = BODY_X[leg] * geometry.body_half_length
    hip_y = side * geometry.yaw_half_width
    # Isaac Go2 uses the opposite sagittal convention to this IK.
    local_vx = -(vx - wz * hip_y)
    local_vy = vy + wz * hip_x

    # One stride is velocity divided by steps per second. Bounds are an extra
    # safeguard; cmd_vel is also limited by the ROS node.
    stride_x = clamp(stride_gain * local_vx / max(frequency, 0.1), -0.24, 0.24)
    stride_y = clamp(stride_gain * local_vy / max(frequency, 0.1), -0.14, 0.14)
    p = (phase + PHASE_OFFSET[leg]) % 1.0

    if p < duty_factor:
        u = p / duty_factor
        travel = 0.5 - u
        lift = 0.0
    else:
        u = (p - duty_factor) / (1.0 - duty_factor)
        # Smooth return: zero horizontal velocity at touchdown/liftoff.
        travel = -0.5 + u - math.sin(2.0 * math.pi * u) / (2.0 * math.pi)
        # Raise quickly, hold the foot high, then lower it smoothly.
        if u < 0.30:
            lift_u = u / 0.30
            lift_shape = lift_u * lift_u * (3.0 - 2.0 * lift_u)
        elif u <= 0.70:
            lift_shape = 1.0
        else:
            lift_u = (1.0 - u) / 0.30
            lift_shape = lift_u * lift_u * (3.0 - 2.0 * lift_u)
        lift = step_height * lift_shape

    return (
        stride_x * travel,
        side * (geometry.hip_length + geometry.nominal_lateral) + stride_y * travel,
        -geometry.nominal_height + lift,
    )


def leg_inverse_kinematics(
    x: float,
    y: float,
    z: float,
    geometry: GaitGeometry,
) -> tuple[float, float, float]:
    """Solve hip-abduction, thigh and calf angles for one 3-DoF leg.

    Axes follow the official Go2 URDF convention: x forward, y left and z up.
    The solution includes the fixed lateral hip link before solving the planar
    thigh and calf chain.
    """
    # Exact 3-D solution including the signed 95.5 mm official hip link.
    side = 1.0 if y >= 0.0 else -1.0
    hip_offset = side * geometry.hip_length
    yz2 = y * y + z * z
    sagittal_down = math.sqrt(max(yz2 - hip_offset * hip_offset, 1e-9))
    hip = math.atan2(y, -z) - math.atan2(hip_offset, sagittal_down)
    l1, l2 = geometry.thigh_length, geometry.calf_length
    distance2 = x * x + sagittal_down * sagittal_down
    cosine_knee = clamp((distance2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2), -1.0, 1.0)
    calf = -math.acos(cosine_knee)
    thigh = math.atan2(x, sagittal_down) - math.atan2(
        l2 * math.sin(calf), l1 + l2 * math.cos(calf)
    )
    # Official URDF joint limits (rad). Keeping margin at the calf extension
    # limit avoids singular, weak configurations.
    hip = clamp(hip, -1.0472, 1.0472)
    thigh = clamp(thigh, -1.5708, 3.4907)
    calf = clamp(calf, -2.7227, -0.86)
    return hip, thigh, calf


def gait_joint_positions(
    phase: float,
    vx: float,
    vy: float,
    wz: float,
    frequency: float,
    duty_factor: float,
    step_height: float,
    stride_gain: float,
    geometry: GaitGeometry,
) -> list[float]:
    positions: list[float] = []
    for leg in LEG_ORDER:
        target = foot_target(
            leg, phase, vx, vy, wz, frequency, duty_factor, step_height,
            stride_gain, geometry
        )
        positions.extend(leg_inverse_kinematics(*target, geometry))
    return positions


def stance_joint_positions(roll: float, pitch: float, geometry: GaitGeometry, yaw: float = 0.0) -> list[float]:
    """Rotate the body while keeping all four nominal feet on the ground."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    positions = []
    for leg in LEG_ORDER:
        hip_x = BODY_X[leg] * geometry.body_half_length
        hip_y = SIDE[leg] * geometry.body_half_width
        foot = (hip_x, hip_y + SIDE[leg] *
                (geometry.hip_length + geometry.nominal_lateral), -geometry.nominal_height)
        cy, sy = math.cos(yaw), math.sin(yaw)
        foot = (cy*foot[0]+sy*foot[1], -sy*foot[0]+cy*foot[1], foot[2])
        # R_body = Ry(pitch) Rx(roll); transform fixed world feet with R_body.T.
        x = cp*foot[0] - sp*foot[2]
        y = sr*sp*foot[0] + cr*foot[1] + sr*cp*foot[2]
        z = cr*sp*foot[0] - sr*foot[1] + cr*cp*foot[2]
        # Isaac's sagittal joint convention is mirrored, as in foot_target.
        positions.extend(leg_inverse_kinematics(hip_x-x, y-hip_y, z, geometry))
    return positions


class InspectionAttitude:
    """Bounded PI compensation for measured body attitude in a static stance."""
    def __init__(self):
        self.integral = [0.0, 0.0]
        self.output = [0.0, 0.0]

    def update(self, target, measured, enabled, dt):
        desired = [0.0, 0.0]
        if enabled:
            for i in range(2):
                self.integral[i] = clamp(self.integral[i] + 0.7*(target[i]-measured[i])*dt, -0.30, 0.30)
                desired[i] = clamp(target[i]+self.integral[i], -0.32, 0.32)
        else:
            self.integral = [0.0, 0.0]
        self.output = [old + clamp(new-old, -0.12*dt, 0.12*dt)
                       for old, new in zip(self.output, desired)]
        return self.output
