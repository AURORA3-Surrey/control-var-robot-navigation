# runs a plan of motion commands (motion_commands.py) on a pose combined from odometry and vicon
# initialize(), then start_control_loop(plan), control_tick() runs one command at a time

import math
import select
import sys
import time
from collections import deque
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_utils import (COMMAND_GAP, SETTLE, PoseFusion, TimedNode, TwistSender,
                       add_yaw_offset_arguments, clamp, ignore_stop_signals, init_ros, normalize,
                       read_yaw_offset, require_fresh_yaw_offset, resolve_yaw_offset,
                       send_zero_burst, stop_on_signals, take_lock, yaw_from_quaternion)
from motion_commands import JERK_FACTOR, PEAK_FACTOR, TrackingCorrection, position_factor

VICON_FRESH = 0.2  # [s] vicon sample older than this does not confirm pose
FRICTION_SLEW = 0.5  # friction compensation rise
PLANAR_CAP = 0.24  # [m/s] x-y speed with friction compensation


def add_motion_arguments(p):
    p.add_argument('--max-speed', type=float, default=0.1)
    p.add_argument('--turn-speed', type=float, default=0.25)
    p.add_argument('--corr-gain', type=float, default=1.5)
    p.add_argument('--corr-damping-gain', type=float, default=0.3)
    p.add_argument('--corr-filter-tau', type=float, default=0.08)
    p.add_argument('--corr-max-d-error', type=float, default=1.0)
    p.add_argument('--position-tol', type=float, default=0.005)
    p.add_argument('--min-speed', type=float, nargs=2)  # [m/s] fwd side, else room or 0 0
    p.add_argument('--min-turn', type=float)  # [rad/s] end of a turn, else room or 0
    # [m/s2 m/s3 rad/s2] ramped stop for tall payloads, else room or instant
    p.add_argument('--soft-stop', type=float, nargs=3)
    # k d v_s for x, y and yaw, friction compensation of the plan, else room or off
    p.add_argument('--friction', type=float, nargs=9)
    p.add_argument('--angle-tol', type=float, default=0.0087)
    p.add_argument('--homing-timeout', type=float, default=5.0)
    p.add_argument('--max-tracking-error', type=float, default=0.2)
    p.add_argument('--rate', type=float, default=25.0)
    p.add_argument('--max-accel', type=float, default=0.3)
    p.add_argument('--max-ang-accel', type=float, default=0.5)
    p.add_argument('--cmd-vel-topic', default='/do150_0092/cmd_vel')
    p.add_argument('--odom-topic', default='/do150_0092/platform/odom')
    p.add_argument('--odom-timeout', type=float, default=0.5)
    p.add_argument('--vicon-topic', default='/vicon/Dingo/Dingo')
    # l1 or r1 held cancels a move
    p.add_argument('--joy-topic', default='/do150_0092/joy_teleop/joy')
    p.add_argument('--joy-cmd-topic', default='/do150_0092/joy_teleop/cmd_vel')
    # longest time without vicon messg before aborting
    p.add_argument('--vicon-timeout', type=float, default=3.0)
    p.add_argument('--fuse-tau', type=float, default=0.2)
    p.add_argument('--max-vicon-jump', type=float, default=0.1)
    p.add_argument('--max-vicon-yaw-jump', type=float, default=0.2)
    add_yaw_offset_arguments(p, '--vicon-yaw-offset-deg')


class MotionNode(TimedNode):

    def __init__(self, args):
        super().__init__('motion_node')
        self.start_sec = self.get_time_sec()
        self.args = args
        self.yaw_offset_deg = resolve_yaw_offset(self, args, args.vicon_yaw_offset_deg)
        self.fusion = PoseFusion(args.fuse_tau, args.max_vicon_jump, args.max_vicon_yaw_jump)
        self.home = None

        self.plan = deque()      # queue of command objects
        self.current_cmd = None  # command being executed

        # filled by on_odom()
        self.pose_seq = 0
        self.last_odom_time = None
        self.pose_stamp = None
        self.last_vicon_msg = None
        self.speed = 0.0         # [m/s]
        self.yaw_rate = 0.0      # [rad/s]
        self.aborted = False
        self.skipped = []  # points not reached
        self.is_finished = False

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.pub = self.create_publisher(TwistStamped, args.cmd_vel_topic, qos)
        feed_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(PoseStamped, args.vicon_topic, self.on_vicon, feed_qos)
        self.create_subscription(Odometry, args.odom_topic, self.on_odom, feed_qos)
        self.create_subscription(Joy, args.joy_topic, self.on_joy, 10)
        self.create_subscription(TwistStamped, args.joy_cmd_topic,
                                 lambda msg: self.joystick_took_over(), 10)
        self.timer_period = 1.0 / self.args.rate
        self.control_timer = None
        self.sender = TwistSender(
            self, self.pub, args.max_accel, args.max_ang_accel, self.timer_period)
        self.correction = TrackingCorrection(self.get_time_sec, args)
        self.compensation = [0.0, 0.0, 0.0]

    def on_odom(self, msg):
        p = msg.pose.pose
        twist = msg.twist.twist
        x, y, yaw = p.position.x, p.position.y, yaw_from_quaternion(p.orientation)
        values = (x, y, yaw, twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(map(math.isfinite, values)):
            return
        self.fusion.update_odom(x, y, yaw)
        self.speed = math.hypot(twist.linear.x, twist.linear.y)
        self.yaw_rate = twist.angular.z
        self.last_odom_time = self.get_time_sec()
        self.pose_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pose_seq += 1

    def on_joy(self, msg):
        if any(msg.buttons[4:6]):  # l1, r1
            self.joystick_took_over()

    def joystick_took_over(self):
        # twist_mux puts the joystick first, once it sends a drive message no resume
        if self.control_timer and not self.is_finished:
            self.sender.reset()
            self.abort('joystick has priority')

    def on_vicon(self, msg):
        q = msg.pose.orientation
        norm = math.sqrt(q.x**2 + q.y**2 + q.z**2 + q.w**2)
        # wait for the first odometry message
        if self.fusion.odom is None or not abs(norm - 1.0) < 0.01:
            return
        x = msg.pose.position.x
        y = msg.pose.position.y
        raw = (x, y, q.x, q.y, q.z, q.w)
        if raw == self.last_vicon_msg:
            return  # tracker paused or in review
        self.last_vicon_msg = raw
        yaw = normalize(yaw_from_quaternion(q) + math.radians(self.yaw_offset_deg))
        if not self.fusion.update_vicon(x, y, yaw, self.get_time_sec()):
            self.get_logger().warning('vicon pose rejected', throttle_duration_sec=1.0)

    def pose(self):
        return self.fusion.pose()

    def verified_pose(self):
        # last accepted vicon pose if recent else None
        if self.get_time_sec() - self.fusion.vicon_time > VICON_FRESH:
            return None
        return self.fusion.vicon

    def send(self, vx=0.0, vy=0.0, wz=0.0, plan=(0.0, 0.0, 0.0)):
        f = self.args.friction or {}
        limits = (self.args.max_accel, self.args.max_accel, self.args.max_ang_accel)
        for i, (v, axis, limit) in enumerate(zip(plan, 'xyz', limits)):
            c = 0.0
            if v and axis in f:
                k, d, v_s = f[axis]
                last, step = self.compensation[i], FRICTION_SLEW * limit * self.timer_period
                c = clamp((k - 1) * v + d * math.tanh(v / v_s), last - step, last + step)
            self.compensation[i] = c
        cx, cy, cz = self.compensation
        self.sender.planar_cap = PLANAR_CAP if f else None
        if not self.sender.send(vx + cx, vy + cy, wz + cz):
            self.abort('commands paused while moving')

    def abort(self, reason):
        self.get_logger().error(f'{reason}, aborting')
        self.aborted = True
        self.is_finished = True

    def correct(self, axis, error, max_speed, tol):
        return self.correction.compute(axis, error, max_speed, tol, self.pose_seq, self.pose_stamp)

    def initialize(self):
        # wait for pose, save starting pose
        self.get_logger().info(f'waiting for {self.args.odom_topic} and {self.args.vicon_topic}')
        deadline = self.get_time_sec() + 10.0
        while rclpy.ok() and self.fusion.anchor is None and self.get_time_sec() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.fusion.odom is None:
            raise RuntimeError(f'no odometry on {self.args.odom_topic} within 10s')
        if self.fusion.anchor is None:
            raise RuntimeError(f'no vicon pose on {self.args.vicon_topic} within 10s')

        # silent until SETTLE after start (publish can stall 0.3 s while dds connects)
        if (left := self.start_sec + SETTLE - self.get_time_sec()) > 0:
            self.get_logger().info(f'standing still {left:.1f} s while ros connects')
        while rclpy.ok() and self.get_time_sec() < self.start_sec + SETTLE:
            rclpy.spin_once(self, timeout_sec=0.02)
        self.home = self.pose()
        self.get_logger().info(f'home: x={self.home[0]:.3f} y={self.home[1]:.3f} '
                               f'yaw={math.degrees(self.home[2]):+.2f} deg')

    def wait_for_line(self):
        # silent until a line comes on stdin then the start pose is taken again
        self.get_logger().info('ready')
        while rclpy.ok() and not select.select([sys.stdin], [], [], 0)[0]:
            rclpy.spin_once(self, timeout_sec=0.02)
        self.home = self.pose()
        return sys.stdin.readline()

    def start_control_loop(self, plan):
        self.get_logger().info(f'{len(plan)} commands planned')
        self.plan.clear()
        self.plan.extend(plan)
        self.last_nudge = self.get_time_sec()
        self.control_timer = self.create_timer(self.timer_period, self.control_tick)

    def control_tick(self):
        if self.is_finished:
            return

        now = self.get_time_sec()

        if now - self.last_odom_time > self.args.odom_timeout:
            self.abort('odometry stale')
            return
        if now - self.fusion.vicon_time > self.args.vicon_timeout:
            self.abort('vicon pose missing, frozen or rejected')
            return

        # if no current command get next from plan
        if self.current_cmd is None:
            if not self.plan:
                fx, fy, fyaw = self.pose()
                self.get_logger().info(
                    f'final at ({fx:+.3f}, {fy:+.3f}) yaw {math.degrees(fyaw):+.1f} deg; '
                    f'dx={fx - self.home[0]:+.3f}m dy={fy - self.home[1]:+.3f}m '
                    f'dyaw={math.degrees(normalize(fyaw - self.home[2])):+.2f} deg')
                if self.skipped:
                    self.get_logger().error(f'skipped {len(self.skipped)} points: {self.skipped}')
                self.get_logger().info('Complete!')
                self.send(0.0, 0.0, 0.0)
                self.is_finished = True
                return

            self.current_cmd = self.plan.popleft()
            self.current_cmd.start_time = now
            self.current_cmd.start_pose = self.pose()
            self.correction.reset()
            self.get_logger().info(f"executing {self.current_cmd.name}")

        if self.current_cmd.step(self, now):
            self.current_cmd = None


def friction_table(f):
    if isinstance(f, list):
        f = dict(zip('xyz', (f[0:3], f[3:6], f[6:9])))
    out = {}
    for axis, p in (f or {}).items():
        k, d, v_s = map(float, p)
        if axis not in ('x', 'y', 'z') or not (0.8 <= k <= 1.5 and 0 <= d <= 0.1 and v_s > 0):
            sys.exit(f'friction {axis}: needs 0.8 <= k <= 1.5, 0 <= d <= 0.1, v_s > 0')
        out[axis] = (k, d, v_s)
    return out


def soft_stop(sender, decel, jerk, ang_decel):
    # ramp the last command to zero within decel, jerk and ang_decel
    clock, last = sender.node.get_time_sec, sender.last_send_time
    if last is None or clock() - last > COMMAND_GAP:
        return  # controller already stopped wheels
    vx, vy, wz = sender.last_vx, sender.last_vy, sender.last_wz
    v = math.hypot(vx, vy)
    duration = max(PEAK_FACTOR * v / decel, math.sqrt(JERK_FACTOR * v / jerk),
                   PEAK_FACTOR * abs(wz) / ang_decel)
    start = clock()
    while (t := (now := clock()) - start) < duration and 0.0 <= now - last <= COMMAND_GAP:
        k = 1.0 - position_factor(t / duration)
        last = now
        sender.publish(k * vx, k * vy, k * wz)
        time.sleep(sender.period)
    # a stall longer than COMMAND_GAP ends the ramp


def run_motion(args, build_plan, read_line=None):
    # check the yaw offset, create the node, run build_plan(args, home), finish with a zero burst
    # read_line(args, line) takes a line from stdin first, the program is started ahead
    # returns exit status, 0 plan finished, 1 aborted, 2 finished but points skipped
    require_fresh_yaw_offset(args, args.vicon_yaw_offset_deg)
    args.friction = friction_table(args.friction)
    init_ros()
    node = MotionNode(args)
    stop_on_signals()

    try:
        node.initialize()
        if read_line:
            read_line(args, node.wait_for_line())
            require_fresh_yaw_offset(args, args.vicon_yaw_offset_deg)
            if read_yaw_offset(args, args.vicon_yaw_offset_deg)[0] != node.yaw_offset_deg:
                raise SystemExit('yaw calibration changed, start again')
        node.lock = take_lock()  # one program moves robot
        node.start_control_loop(build_plan(args, node.home))
        while rclpy.ok() and not node.is_finished:
            rclpy.spin_once(node, timeout_sec=0.1)

    except KeyboardInterrupt:
        node.get_logger().warning('stop requested')
        node.aborted = True
    except Exception as exc:
        node.get_logger().error(f'{exc}')
        raise
    finally:
        node.is_finished = True
        if args.soft_stop:
            stop_on_signals()  # second ctrl-c skips the ramp
            try:
                soft_stop(node.sender, *args.soft_stop)
            except (KeyboardInterrupt, Exception) as exc:
                node.get_logger().warning(f'soft stop cut short: {exc!r}')
        ignore_stop_signals()
        node.sender.reset()
        if node.sender.last_send_time is not None:
            send_zero_burst(node, 10, 0.02)
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
    return 1 if node.aborted else 2 if node.skipped else 0
