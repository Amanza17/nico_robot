#!/usr/bin/env python3
"""Pseudo-guided mode: the person holds a direction, Nav2 finds the way.

Up keeps going forward, left/right take that direction, down turns around. The heading
is fixed when the joystick is pushed, so holding "left" is one turn and not a spin.
With something in the way, the planner looks for a whole detour to the other side of it.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, Vector3
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from simple_hri_interfaces.srv import Speech
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from motion_core import stopwatch


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def choose_goal(grid, x, y, heading, max_distance=2.5, min_distance=0.7,
                max_deviation=math.radians(45), blocked=60):
    """Longest nearly straight free ray around heading; None if there is no way through.

    grid is (cells[row, col] with -1 unknown, resolution, origin_x, origin_y), and x, y and
    heading are in its frame. Returns (x, y, heading).
    """
    cells, resolution, ox, oy = grid
    best, best_score = None, -math.inf
    for deviation in np.arange(0.0, max_deviation + 1e-6, math.radians(7.5)):
        for sign in ((1,) if deviation == 0 else (1, -1)):
            angle = heading + sign*deviation
            reach = 0.0
            for distance in np.arange(resolution, max_distance + 1e-6, resolution):
                col = int((x + distance*math.cos(angle) - ox)//resolution)
                row = int((y + distance*math.sin(angle) - oy)//resolution)
                if not (0 <= row < cells.shape[0] and 0 <= col < cells.shape[1]):
                    break
                # The robot may start inside an inflated area, so only judge past 0.4 m.
                if distance > 0.4 and cells[row, col] >= blocked:
                    break
                reach = distance
            reach -= 0.2  # keep the goal off whatever ended the ray
            if reach < min_distance:
                continue
            score = reach*math.cos(deviation) - 0.8*deviation
            if score > best_score:
                best_score = score
                best = (x + reach*math.cos(angle), y + reach*math.sin(angle), wrap(angle))
    return best


def way_blocked(grid, x, y, goal, blocked=60):
    """Something has appeared between the robot and its goal."""
    cells, resolution, ox, oy = grid
    length = math.hypot(goal[0]-x, goal[1]-y)
    for distance in np.arange(0.4, length, resolution):
        col = int((x + (goal[0]-x)*distance/length - ox)//resolution)
        row = int((y + (goal[1]-y)*distance/length - oy)//resolution)
        if 0 <= row < cells.shape[0] and 0 <= col < cells.shape[1] and cells[row, col] >= blocked:
            return True
    return False


def judge_detour(path, x, y, heading, max_aside=3.2, max_ratio=1.7):
    """Side (+1 left, -1 right) of a path that goes round something; None if it is not what the person asked for."""
    path = np.asarray(path, float).reshape(-1, 2)
    if len(path) < 2:
        return None
    c, s = math.cos(heading), math.sin(heading)
    ahead = c*(path[:, 0]-x)+s*(path[:, 1]-y)
    aside = c*(path[:, 1]-y)-s*(path[:, 0]-x)
    length = float(np.hypot(*np.diff(path, axis=0).T).sum())
    if ahead[-1] < 2.0 or length > max_ratio*ahead[-1] or np.abs(aside).max() > max_aside or ahead.min() < -1.0:
        return None
    return 1 if aside[np.abs(aside).argmax()] > 0 else -1


class Standing:
    """Whether the person pushes and Nico neither walks nor turns: Nav2 found no way and nobody said it.

    Standing on the road, the map only opens the few metres to leave it. Pushing along the road did nothing at all,
    in silence (Gazebo): the goal is renewed every two seconds and never gets to fail."""

    def __init__(self, patience=4.0, step=0.12, turn=math.radians(8)):
        self.patience, self.step, self.turn = patience, step, turn
        self.pose = self.since = None

    def update(self, now, pose):
        """pose = (x, y, yaw), or None when nobody pushes. True while it has been still for too long."""
        if pose is None or self.pose is None or math.dist(pose[:2], self.pose[:2]) > self.step or abs(
                wrap(pose[2]-self.pose[2])) > self.turn:
            self.pose, self.since = pose, now
        return self.pose is not None and now-self.since > self.patience


class PseudoGuided(Node):
    def __init__(self):
        super().__init__('pseudo_guided')
        self.seconds = stopwatch(self)
        for name, value in dict(base_frame='base', costmap_topic='/local_costmap/costmap',
                                goal_distance=2.5, renew_distance=1.4).items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        self.owner = 'none'
        self.direction, self.direction_time = (0, 0), -math.inf
        self.active_direction = (0, 0)
        self.heading = self.aside = None  # aside: where the current side step began
        self.grid = None
        self.goal = None
        self.sent_time = -math.inf
        self.generation = 0
        self.goal_handle = None
        self.no_way_since = None
        self.told, self.warned = False, -math.inf
        self.standing, self.told_standing = Standing(), False
        self.waiting = None  # since when somebody pushes and Nav2 is not ready; inf once it has been said
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.detour, self.asking, self.asked_time = False, False, -math.inf
        self.spin = ActionClient(self, Spin, '/spin')
        self.turning = self.refused = False  # refused: it has said no, until the person lets go
        self.start = None  # where the push began
        self.speech = self.create_client(Speech, '/tts_service')
        self.status = self.create_publisher(String, '/nico/guided/state', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/nico/motion/owner', self.set_owner, latched)
        self.create_subscription(Vector3, '/nico/ring/direction', self.set_direction, 10)
        self.create_subscription(OccupancyGrid, self.p('costmap_topic'), self.set_grid, latched)
        self.create_timer(0.1, self.tick)

    def set_owner(self, msg):
        self.owner = msg.data

    def set_direction(self, msg):
        self.direction, self.direction_time = (int(msg.y), int(msg.x)), self.seconds()

    def set_grid(self, msg):
        info = msg.info
        self.grid = (np.asarray(msg.data, np.int8).reshape(info.height, info.width),
                     info.resolution, info.origin.position.x, info.origin.position.y)
        self.grid_frame, self.grid_time = msg.header.frame_id, self.seconds()

    def release(self):
        """Cancel our goal, including one that has not been accepted yet."""
        self.generation += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle = self.goal = None
        self.active_direction, self.heading, self.aside = (0, 0), None, None
        self.no_way_since, self.told = None, False
        self.detour = self.asking = self.turning = self.refused = False

    def turn_back(self, yaw):
        """Turn on the spot. Nav2 only plans forwards: on a narrow pavement it went on for 4 m looking for room to turn,
        just the opposite of what the person asked for (Gazebo)."""
        self.turning, own = True, self.generation
        goal = Spin.Goal(target_yaw=wrap(self.heading-yaw))
        goal.time_allowance.sec = 15

        def turned(done):
            if own == self.generation:
                self.goal_handle, self.turning = None, False
                if not done:
                    self.refuse('Aquí no puedo dar la vuelta.')

        def answered(future):
            handle = future.result()
            if not handle.accepted:
                turned(False)
            elif own != self.generation:
                handle.cancel_goal_async()
            else:
                self.goal_handle = handle
                handle.get_result_async().add_done_callback(
                    lambda result: turned(result.result().status == GoalStatus.STATUS_SUCCEEDED))
        self.spin.send_goal_async(goal).add_done_callback(answered)

    def refuse(self, text):
        """Stand still, say it, and nothing else until the person lets go or chooses another direction."""
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.generation += 1
        self.goal_handle = self.goal = None
        self.detour = self.asking = self.turning = False
        self.refused = True
        if self.speech.service_is_ready():
            self.speech.call_async(Speech.Request(text=text))

    def pose(self, x, y, heading, frame):
        message = PoseStamped()
        message.header.frame_id, message.header.stamp = frame, self.get_clock().now().to_msg()
        message.pose.position.x, message.pose.position.y = float(x), float(y)
        message.pose.orientation.z, message.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
        return message

    def ask_detour(self, x, y, distances=(8.0, 6.5, 5.0, 3.5)):
        """Ask the planner for a way to a point straight ahead.

        The farthest first: a near one may be inside the car in the way, which looks free because nobody sees it.
        """
        self.asking, self.asked_time = True, self.seconds()
        own, heading, frame = self.generation, self.heading, self.grid_frame
        ahead = distances[0]
        goal = ComputePathToPose.Goal(use_start=False, goal=self.pose(
            x+ahead*math.cos(heading), y+ahead*math.sin(heading), heading, frame))

        def planned(future):
            if own != self.generation or not self.asking:
                return  # the person let go or changed direction
            side, result = None, future.result()
            if result.status == GoalStatus.STATUS_SUCCEEDED and result.result.path.poses:
                path = self.in_frame(result.result.path, frame)
                side = judge_detour(path, x, y, heading) if path is not None else None
            if side:
                self.asking, self.detour = False, True
                self.say_obstacle(side, self.seconds())
                self.send_goal((*path[-1], heading), self.seconds())
            elif len(distances) > 1:
                self.ask_detour(x, y, distances[1:])
            else:
                self.asking = False

        def answered(future):
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(planned)
            elif own == self.generation:
                self.asking = False
        self.planner.send_goal_async(goal).add_done_callback(answered)

    def in_frame(self, path, frame):
        points = np.array([(p.pose.position.x, p.pose.position.y) for p in path.poses])
        if path.header.frame_id == frame:
            return points
        try:
            tf = self.tf.lookup_transform(frame, path.header.frame_id, rclpy.time.Time()).transform
        except Exception as exc:
            self.get_logger().warning(f'Detour: {exc}', throttle_duration_sec=3.0)
            return None
        yaw = yaw_of(tf.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        return points @ np.array([[c, s], [-s, c]]) + (tf.translation.x, tf.translation.y)

    def say_obstacle(self, side, now):
        if now-self.warned > 4.0 and self.speech.service_is_ready():
            self.warned = now
            self.speech.call_async(Speech.Request(
                text=f'Obstáculo. Lo rodeamos por la {"izquierda" if side > 0 else "derecha"}.'))

    def send_goal(self, goal, now):
        self.goal, self.sent_time = goal, now
        self.generation += 1
        self.nav.send_goal_async(NavigateToPose.Goal(pose=self.pose(*goal, self.grid_frame))).add_done_callback(
            lambda future, own=self.generation: self.accepted(future, own))
        self.status.publish(String(data='moving'))

    def may_step_aside(self, x, y):
        """At most 1.2 m to the side per obstacle, so that a wall does not drag the person along it.

        Only going forward: whoever asks for the left between a wall and a kerb would be taken along the pavement."""
        if self.active_direction[1] <= 0:
            return False
        c, s = math.cos(self.heading), math.sin(self.heading)
        if self.aside:
            dx, dy = x-self.aside[0], y-self.aside[1]
            if c*dx + s*dy <= 1.0:
                return abs(c*dy - s*dx) < 1.2
        self.aside = x, y
        return True

    def accepted(self, future, generation):
        handle = future.result()
        if not handle.accepted:
            if generation == self.generation:
                self.goal = None
            return
        if generation != self.generation:
            handle.cancel_goal_async()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda _, own=handle: self.finished(own))

    def finished(self, handle):
        if self.goal_handle is handle:
            self.goal_handle = self.goal = None
            self.detour = False

    def tick(self):
        now = self.seconds()
        direction = self.direction if now - self.direction_time < 0.4 else (0, 0)
        if self.owner != 'guided' or direction == (0, 0):
            if self.active_direction != (0, 0) or self.goal_handle:
                self.release()
            self.waiting, self.told_standing = None, False
            self.standing.update(now, None)
            self.status.publish(String(data='idle'))
            return
        if self.grid is None or now - self.grid_time > 2.0 or not self.nav.server_is_ready():
            self.status.publish(String(data='waiting_nav2'))
            self.waiting = now if self.waiting is None else self.waiting
            if now-self.waiting > 1.0 and self.speech.service_is_ready():
                self.speech.call_async(Speech.Request(text='Todavía me estoy preparando. Espera un momento.'))
                self.waiting = math.inf
            return
        self.waiting = None
        try:
            tf = self.tf.lookup_transform(self.grid_frame, self.p('base_frame'),
                                          rclpy.time.Time()).transform
        except Exception as exc:
            self.get_logger().warning(f'No robot pose: {exc}', throttle_duration_sec=3.0)
            return
        x, y, yaw = tf.translation.x, tf.translation.y, yaw_of(tf.rotation)
        if direction != self.active_direction:
            left, forward = direction
            back = forward < 0 and self.spin.server_is_ready()
            if self.turning or back:
                self.release()  # turning and walking at the same time would fight for the legs
            self.active_direction, self.refused, self.start = direction, False, (x, y)
            self.heading = wrap(yaw + math.atan2(left, forward))
            self.standing.update(now, None)
            self.told_standing = False
            self.goal, self.no_way_since, self.told, self.aside = None, None, False, None
            self.detour = self.asking = False
            self.generation += 1
            if back:
                self.turn_back(yaw)
        if self.turning or self.refused:
            self.standing.update(now, None)
            self.status.publish(String(data='turning' if self.turning else 'no_way'))
            return
        if math.cos(self.heading)*(x-self.start[0])+math.sin(self.heading)*(y-self.start[1]) < -1.2:
            self.refuse('Por ahí no hay paso.')  # the way that Nav2 found goes the other way
            return
        if not self.standing.update(now, (x, y, yaw)):
            self.told_standing = False
        elif not self.told and not self.told_standing and self.speech.service_is_ready():
            self.told_standing = True  # it keeps trying: whatever is in the way may move
            self.speech.call_async(Speech.Request(text='Por ahí no hay paso.'))
        if self.detour and self.goal:
            if math.hypot(self.goal[0]-x, self.goal[1]-y) > self.p('renew_distance'):
                self.status.publish(String(data='detour'))
                return
            self.detour = False  # on the other side: straight on again
        near = self.goal and math.hypot(self.goal[0]-x, self.goal[1]-y) < self.p('renew_distance')
        blocked = bool(self.goal) and way_blocked(self.grid, x, y, self.goal)
        # Renew early so Nav2 replaces the goal while walking instead of stopping at each one.
        if self.goal and not near and not blocked and now - self.sent_time < 2.0:
            self.status.publish(String(data='moving'))
            return
        if self.goal and now - self.sent_time < 0.5:
            return
        goal = choose_goal(self.grid, x, y, self.heading, self.p('goal_distance'))
        if goal is None or abs(wrap(goal[2]-self.heading)) > math.radians(20):
            # Something in the way. Feeling for free angles zigzags; a planned detour does not.
            if self.asking and now-self.asked_time < 1.5:
                return
            if now-self.asked_time > 1.5 and self.planner.server_is_ready():
                self.ask_detour(x, y)
                return
        if goal is None and self.may_step_aside(x, y):
            # Too close to go round within 45 degrees: a short step almost sideways opens the way.
            goal = choose_goal(self.grid, x, y, self.heading, 1.0, min_distance=0.45,
                               max_deviation=math.radians(75))
        if goal is None:
            self.no_way_since = self.no_way_since or now
            if now - self.no_way_since > 1.0:
                if self.goal_handle:
                    self.goal_handle.cancel_goal_async()
                if not self.told and not self.told_standing and self.speech.service_is_ready():
                    self.speech.call_async(Speech.Request(text='Por ahí no hay paso.'))
                self.told = True
            self.status.publish(String(data='no_way'))
            return
        self.no_way_since, self.told = None, False
        side = wrap(goal[2]-self.heading)
        if blocked and abs(side) > math.radians(7):
            self.say_obstacle(side, now)
        self.send_goal(goal, now)


def main():
    rclpy.init()
    node = PseudoGuided()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
