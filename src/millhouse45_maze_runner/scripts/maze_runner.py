#!/usr/bin/env python3
"""
Brian Huntley
Ankit Mehta
Final - maze_runner
"""

# Our brain for the final: follow the signs through the maze.
# Same idea as the Lab 4 behavior_manager, but here the states run one after another:
# each state does one job, and when it is done it hands off to the next one. The robot is stopped for every decision.
#
#   ALIGN    -> square up to the wall in front with the lidar and move to STOP_DIST from it
#   CLASSIFY -> look at the wall: VOTES camera frames through our Lab 6 KNN, majority vote
#   TURN     -> turn in place to a target heading (odom yaw)
#   DRIVE    -> drive straight, hold the heading, stay centered between side walls, stop at the next wall
#   DONE     -> goal sign read: stop and beep
#
# What each sign does (label numbers from the Lab 6 dataset):
#   0 empty wall           -> peek: turn PEEK_ANGLE to each side and read again (sign may be off-center
#                             when the alley is narrower than the wall). Still empty -> look around:
#                             turn 90 deg left and look again (4 headings in total)
#   1 left                 -> turn +90, then drive to the next wall
#   2 right                -> turn -90, then drive to the next wall
#   3 do not enter, 4 stop -> turn 180, then drive to the next wall
#   5 goal                 -> DONE
# If a sign is read but the wall is still far away, drive up to it first and read it again up close.
#
# Transitions:
#   WAIT     --(scan, odom and camera arrived)--> ALIGN if a wall is close, else CLASSIFY
#   DRIVE    --(front <= stop_dist)--> ALIGN
#   ALIGN    --(square and at stop_dist, or timeout)--> CLASSIFY
#   CLASSIFY --(goal, at wall)--> DONE
#   CLASSIFY --(left/right/turn around, at wall)--> TURN --> DRIVE (or ALIGN if a wall is right there)
#   CLASSIFY --(any sign, wall far away)--> DRIVE
#   CLASSIFY --(empty wall, after ALIGN)--> TURN +-peek_angle --> CLASSIFY  (more open side first, then the other)
#   CLASSIFY --(empty wall, peeks used up)--> TURN +90 --> CLASSIFY   (after 4 empty looks: turn to the most open side and drive)
#
#   subscribes: /scan, /odom, /image_raw/compressed
#   publishes:  /cmd_vel
#   calls:      /sound (beep at the goal)

import math
import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, CompressedImage
from turtlebot3_msgs.srv import Sound

from knn import load_model, predict_image

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    durability=QoSDurabilityPolicy.VOLATILE,
    depth=1
)

# Labels from the Lab 6 dataset
EMPTY, LEFT, RIGHT, DO_NOT_ENTER, STOP, GOAL = 0, 1, 2, 3, 4, 5
NAMES = ['empty', 'left', 'right', 'do not enter', 'stop', 'goal']
TURN_FOR_SIGN = {LEFT: 90.0, RIGHT: -90.0, DO_NOT_ENTER: 180.0, STOP: 180.0}

# Tunable from the command line / launch file (ros2 run ... --ros-args -p stop_dist:=0.45)
PARAMS = {
    'stop_dist': 0.40,      # m, lidar to front wall where we stop and read the sign. Match the training photos
    'wall_dist': 0.70,      # m, front closer than this = "we are at a wall" (align and read, do not drive)
    'drive_speed': 0.15,    # m/s
    'turn_speed': 0.6,      # rad/s, top speed while turning in place
    'votes': 7,             # camera frames per reading
    'min_agree': 4,         # frames that must agree, otherwise read again
    'settle_time': 0.6,     # s, wait after stopping so the camera frame is not blurry or old
    'peek_angle': 40.0,     # deg, how far we turn to each side to look for an off-center sign
    'camera_topic': '/image_raw/compressed',
    'model_path': '',       # empty = model/sign_knn.npz installed with this package
}

# Gains and limits (not worth tuning live)
K_HEADING = 1.5         # DRIVE: heading error (rad) -> angular speed
K_CENTER = 1.0          # DRIVE: (left - right) wall distance (m) -> angular speed
CENTER_MAX = 0.6        # m, only center when both side walls are closer than this
K_ALIGN = 3.0           # ALIGN: (left diagonal - right diagonal) (m) -> angular speed
K_DIST = 0.8            # ALIGN: distance error (m) -> linear speed
ALIGN_DIAG = 25.0       # deg, the two diagonal beams ALIGN compares
ALIGN_TOL = 0.015       # m, diagonals this close = square to the wall
DIST_TOL = 0.02         # m
ALIGN_TIMEOUT = 4.0     # s, give up squaring and read anyway
K_TURN = 2.0            # TURN: heading error (rad) -> angular speed
MIN_TURN_SPEED = 0.15   # rad/s, so the turn does not stall right before the target
TURN_TOL = math.radians(2.0)
MAX_ANGULAR = 0.6       # rad/s, limit while driving / aligning
MAX_RETRIES = 2         # extra readings when the vote is split


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(x, limit):
    return max(-limit, min(limit, x))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def range_at(scan, angle_deg, half_width_deg=10.0):
    # Median lidar distance in a small cone around angle_deg (0 = straight ahead, + = left). inf if nothing valid.
    readings = []
    for i, r in enumerate(scan.ranges):
        beam = math.degrees(scan.angle_min + i * scan.angle_increment)
        diff = (beam - angle_deg + 180.0) % 360.0 - 180.0
        if abs(diff) <= half_width_deg and scan.range_min < r < scan.range_max:
            readings.append(r)
    return float(np.median(readings)) if readings else math.inf


class MazeRunner(Node):
    def __init__(self):
        super().__init__('maze_runner')
        for name, default in PARAMS.items():
            self.declare_parameter(name, default)
        self.p = {name: self.get_parameter(name).value for name in PARAMS}

        model_path = self.p['model_path'] or os.path.join(
            get_package_share_directory('millhouse45_maze_runner'), 'model', 'sign_knn.npz')
        self.model = load_model(model_path)
        self.get_logger().info(f'Loaded KNN model from {model_path}')

        self.scan = None
        self.yaw = None
        self.got_image = False

        self.state = None
        self.state_start = 0.0
        self.target_yaw = 0.0     # heading we hold while driving (snapped after every align / turn)
        self.turn_target = 0.0
        self.after_turn = 'AUTO'  # where TURN goes when done: 'CLASSIFY', 'PEEK' or 'AUTO' (drive, or align if a wall is close)
        self.peeks = []           # peek angles still to try at this wall
        self.peeking = False      # the current reading is from a peek (robot turned away from the wall)
        self.votes = []
        self.retries = 0
        self.looks = 0            # empty walls seen in a row while looking around
        self.beeped = False

        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 5)
        self.sound_client = self.create_client(Sound, '/sound')
        self.create_subscription(LaserScan, '/scan', self.scan_callback, SENSOR_QOS)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(CompressedImage, self.p['camera_topic'], self.image_callback, SENSOR_QOS)
        self.create_timer(0.05, self.step)   # 20 Hz

        self.set_state('WAIT', 'waiting for /scan, /odom and the camera')

    # ---------------- sensors ----------------
    def scan_callback(self, msg):
        self.scan = msg

    def odom_callback(self, msg):
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def image_callback(self, msg):
        self.got_image = True
        # Only spend CPU on the classifier while we are reading a sign
        if self.state != 'CLASSIFY' or len(self.votes) >= self.p['votes']:
            return
        if self.now() - self.state_start < self.p['settle_time']:
            return
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if image is not None:
            self.votes.append(predict_image(self.model, image))

    # ---------------- helpers ----------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state, why=''):
        self.state = state
        self.state_start = self.now()
        if state == 'CLASSIFY':
            self.votes = []
        self.get_logger().info(f'-> {state}  ({why})')

    def drive(self, v, w):
        twist = Twist()
        twist.linear.x = float(v)
        twist.angular.z = float(w)
        self.cmd_publisher.publish(twist)

    def stop_robot(self):
        self.drive(0.0, 0.0)

    def front(self):
        return range_at(self.scan, 0.0)

    def start_turn(self, degrees, after, why):
        self.turn_target = wrap(self.target_yaw + math.radians(degrees))
        self.after_turn = after
        self.set_state('TURN', f'{degrees:+.0f} deg, {why}')

    def go_on(self, why):
        # After a turn: if a wall is right there, square up and read it, otherwise drive to the next wall
        if self.front() < self.p['wall_dist']:
            self.set_state('ALIGN', why + ', wall right in front')
        else:
            self.set_state('DRIVE', why)

    # ---------------- state machine ----------------
    def step(self):
        if self.state == 'WAIT':
            if self.scan is not None and self.yaw is not None and self.got_image:
                self.target_yaw = self.yaw
                self.looks = 0
                self.go_on_or_look('start')
            return
        handler = getattr(self, 'step_' + self.state.lower())
        handler()

    def go_on_or_look(self, why):
        # Start of the run: square up if facing a wall, otherwise look at what is in front
        if self.front() < self.p['wall_dist']:
            self.set_state('ALIGN', why)
        else:
            self.set_state('CLASSIFY', why + ', no wall close, look anyway')

    def step_drive(self):
        front = self.front()
        if front <= self.p['stop_dist'] + DIST_TOL:
            self.stop_robot()
            self.set_state('ALIGN', f'wall at {front:.2f} m')
            return

        # Hold the heading, and nudge toward the middle of the corridor when both side walls are there
        w = K_HEADING * wrap(self.target_yaw - self.yaw)
        left, right = range_at(self.scan, 90.0), range_at(self.scan, -90.0)
        if left < CENTER_MAX and right < CENTER_MAX:
            w += K_CENTER * (left - right)

        # Slow down as the wall gets close
        v = min(self.p['drive_speed'], max(0.05, 0.5 * (front - self.p['stop_dist'])))
        self.drive(v, clamp(w, MAX_ANGULAR))

    def step_align(self):
        front = self.front()
        left_diag = range_at(self.scan, ALIGN_DIAG, 5.0)
        right_diag = range_at(self.scan, -ALIGN_DIAG, 5.0)

        # Wall straight ahead -> both diagonal beams are the same length.
        # Turned a bit left -> left diagonal is longer -> turn right (negative w).
        diag_error = 0.0 if math.isinf(left_diag) or math.isinf(right_diag) else left_diag - right_diag
        dist_error = 0.0 if math.isinf(front) else front - self.p['stop_dist']

        square = abs(diag_error) < ALIGN_TOL and abs(dist_error) < DIST_TOL
        if square or self.now() - self.state_start > ALIGN_TIMEOUT:
            self.stop_robot()
            self.target_yaw = self.yaw   # squared to the wall = new heading reference, removes odom drift
            self.retries = 0
            # If the straight reading is empty, peek toward the more open side first (the wall sticks out past
            # the alley on that side, so that is where an off-center sign usually is), then the other side
            peek = self.p['peek_angle']
            first = peek if range_at(self.scan, 90.0) > range_at(self.scan, -90.0) else -peek
            self.peeks = [first, -first]
            self.peeking = False
            self.set_state('CLASSIFY', 'square to the wall' if square else 'align timeout, read anyway')
            return

        self.drive(clamp(K_DIST * dist_error, 0.08), clamp(-K_ALIGN * diag_error, MAX_ANGULAR))

    def step_classify(self):
        self.stop_robot()
        if len(self.votes) < self.p['votes']:
            return

        counts = np.bincount(self.votes, minlength=len(NAMES))
        label = int(counts.argmax())
        summary = ', '.join(f'{NAMES[i]}={c}' for i, c in enumerate(counts) if c)
        self.get_logger().info(f'votes: {summary}')

        if counts[label] < self.p['min_agree'] and self.retries < MAX_RETRIES:
            self.retries += 1
            self.set_state('CLASSIFY', f'split vote, reading again ({self.retries}/{MAX_RETRIES})')
            return
        self.retries = 0
        front = self.front()

        if label == EMPTY:
            if self.peeks:
                angle = self.peeks.pop(0)
                self.peeking = True
                self.start_turn(angle, 'PEEK', 'empty straight on, peeking for an off-center sign')
                return
            self.peeking = False
            if self.looks < 3:
                self.looks += 1
                self.start_turn(90.0, 'CLASSIFY', f'empty wall, looking around ({self.looks}/3)')
            else:
                # Looked all 4 ways and saw nothing: head for the most open side and read the next wall
                self.looks = 0
                best = max([0.0, 90.0, -90.0, 180.0], key=lambda a: range_at(self.scan, a))
                self.start_turn(best, 'AUTO', 'no sign anywhere, going to the most open side')
            return

        self.looks = 0
        self.peeks = []
        # (a peek looks at the wall at an angle, so the front distance there says nothing about how far the wall is)
        if not self.peeking and front > self.p['wall_dist']:
            self.set_state('DRIVE', f'saw {NAMES[label]} on a far wall ({front:.2f} m), going closer to read it again')
            return

        self.peeking = False
        if label == GOAL:
            self.set_state('DONE', 'GOAL sign read')
            return

        self.start_turn(TURN_FOR_SIGN[label], 'AUTO', f'sign: {NAMES[label]}')

    def step_turn(self):
        error = wrap(self.turn_target - self.yaw)
        if abs(error) < TURN_TOL:
            self.stop_robot()
            if self.after_turn == 'PEEK':
                # keep target_yaw = the squared-up heading, so the next turn (or peek) is measured from the wall
                self.set_state('CLASSIFY', 'peek done, look')
                return
            self.target_yaw = self.turn_target
            if self.after_turn == 'CLASSIFY':
                self.set_state('CLASSIFY', 'turn done, look')
            else:
                self.go_on('turn done')
            return
        speed = min(self.p['turn_speed'], max(MIN_TURN_SPEED, K_TURN * abs(error)))
        self.drive(0.0, math.copysign(speed, error))

    def step_done(self):
        self.stop_robot()
        if not self.beeped and self.sound_client.service_is_ready():
            self.sound_client.call_async(Sound.Request(value=1))
            self.beeped = True
            self.get_logger().info('GOAL REACHED - beep')


def main():
    rclpy.init()
    node = MazeRunner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
