# motion commands for the motion node, commands follow a jerk-limited (double-s) profile
# step(node, now) is called once per control tick and returns True when done
# node is the MotionNode which provides 'args', 'pose()', 'send()', 'correct()',
# 'verified_pose()', 'abort()', 'skipped', 'speed', 'yaw_rate', 'home' and the 'plan' queue

from nav_utils import clamp, normalize
import math
import statistics
from collections import deque

PEAK_FACTOR = 35.0/16.0    # peak slope of position_factor, for soft stop
JERK_FACTOR = 7.52         # largest slope of its velocity
SMOOTH_TIME = 0.48         # [s] moving average of the trapezoid
HEADROOM = 0.8             # profile accel share
LAG = 0.14                 # [s] wheel lag
STILL = 0.02               # [rad/s] turn rate taken as standing
NUDGES = 10                # most nudges per turn
SLIDE_MAX = 0.20           # [m] a turn sliding further off its spot aborts
NUDGE_PAUSE = 1.2          # [s] 1.0 after the last nudge ends
HEADING_GAIN = 1.8         # yaw P-gain for heading hold
HEADING_FIX_LIMIT = 0.5    # heading_fix clamp
LAG_FREE = 0.06            # [m] behind the plan up to this the plan runs on time
LAG_HOLD = 0.12            # [m] behind the plan this far the plan waits (carpet is slower)
MEASURE = (0.5, 1.5)       # [s] after a stop, the pose is measured between these times
MEASURE_SAMPLES = 10       # least vicon samples for measure
MEASURE_SD = 0.0003        # [m] still robot gives 0.0001
NO_PROGRESS = (2.0, 0.02)  # [s] [m] abort if the robot gains less along the line meanwhile


def world_to_body(vx_world, vy_world, yaw):
    # rotate world velocity into robot body frame
    c, s = math.cos(yaw), math.sin(yaw)
    vx_body = vx_world * c + vy_world * s
    vy_body = -vx_world * s + vy_world * c
    return vx_body, vy_body


def position_factor(tau):
    tau = clamp(tau, 0.0, 1.0)
    return 35 * tau**4 - 84 * tau**5 + 70 * tau**6 - 20 * tau**7


def push(v, error, min_speed, tol):
    # wheels stall below min_speed
    return math.copysign(min_speed, error) if abs(error) > tol / 2 and abs(v) < min_speed else v


class Profile:
    # trapezoid velocity (peak speed, accel) smoothed by moving average
    # position and velocity are fractions of the distance

    def __init__(self, distance, speed, accel):
        d = abs(distance)
        self.duration = 0.0
        if d <= 0 or speed <= 0 or accel <= 0:
            return
        self.a = accel
        self.ramp = min(speed / accel, math.sqrt(d / accel))  # triangle if too short
        self.peak = accel * self.ramp
        self.end = d / self.peak + self.ramp                  # trapezoid length
        self.d = d
        self.duration = self.end + SMOOTH_TIME

    def trap(self, t):
        # trapezoid position
        a, r, d, e = self.a, self.ramp, self.d, self.end
        if t <= r:
            return a * max(t, 0.0)**2 / 2
        if t <= e - r:
            return a * r * r / 2 + self.peak * (t - r)
        return d - a * max(e - t, 0.0)**2 / 2

    def trap_integral(self, t):
        a, r, d, e = self.a, self.ramp, self.d, self.end
        if t <= r:
            return a * max(t, 0.0)**3 / 6
        if t <= e - r:
            return a * r**3 / 6 + a * r * r / 2 * (t - r) + self.peak * (t - r)**2 / 2
        return d * (t - e / 2) + a * max(e - t, 0.0)**3 / 6

    def position(self, t):
        if self.duration <= 0 or t >= self.duration:
            return 1.0
        return (self.trap_integral(t) - self.trap_integral(t - SMOOTH_TIME)) / SMOOTH_TIME / self.d

    def velocity(self, t):
        if self.duration <= 0 or t >= self.duration:
            return 0.0
        return (self.trap(t) - self.trap(t - SMOOTH_TIME)) / SMOOTH_TIME / self.d


def heading_hold(node, error):
    # yaw rate that removes error
    limit = HEADING_FIX_LIMIT * node.args.turn_speed
    return clamp(HEADING_GAIN * error, -limit, limit)


class TrackingCorrection:
    # single axis pd correction followed by lp filter

    def __init__(self, clock, args):
        self.clock = clock  # node time in seconds
        self.a = args
        self.state = {}     # axis to (error, stamp, now, seq) of the last sample used for d error
        self.filtered = {}  # axis to (value, time) of the last filter output

    def reset(self):
        self.state.clear()
        self.filtered.clear()

    def compute(self, axis, error, max_speed, tol, pose_seq, pose_stamp):
        gain, damping_gain = self.a.corr_gain, self.a.corr_damping_gain
        now = self.clock()
        seq = pose_seq
        stamp = pose_stamp if pose_stamp is not None else now
        prev = self.state.get(axis)
        d_error = 0.0

        if prev is None:
            self.state[axis] = (error, stamp, now, seq)
        else:
            prev_error, prev_stamp, prev_now, prev_seq = prev
            if seq != prev_seq:
                dt = stamp - prev_stamp if stamp > prev_stamp else now - prev_now
                if dt > 1e-6:
                    d_error = (error - prev_error) / dt
                    d_error = clamp(d_error, -self.a.corr_max_d_error, self.a.corr_max_d_error)
                self.state[axis] = (error, stamp, now, seq)

        if abs(error) <= tol:
            raw_target = 0.0
        else:
            raw_target = gain * error + damping_gain * d_error
            raw_target = clamp(raw_target, -max_speed, max_speed)

        prev_filt = self.filtered.get(axis)
        if prev_filt is None or self.a.corr_filter_tau <= 0:
            filtered = raw_target
        else:
            prev_val, prev_t = prev_filt
            dt_f = now - prev_t
            alpha = clamp(dt_f / (self.a.corr_filter_tau + dt_f), 0.0, 1.0)
            filtered = prev_val + (raw_target - prev_val) * alpha

        self.filtered[axis] = (filtered, now)
        return filtered


class Command:
    name = ''
    start_time = 0.0
    start_pose = (0.0, 0.0, 0.0)  # set by the node when the command is started

    def step(self, node, now):
        raise NotImplementedError

    def skip(self):
        pass  # called when point is skipped


class Wait(Command):
    name = 'wait'

    def __init__(self, duration):
        self.duration = duration

    def step(self, node, now):
        elapsed = now - self.start_time
        node.send(0.0, 0.0, 0.0)
        return elapsed >= self.duration


class MeasurePose(Command):
    # robot is still, gives done() the median vicon pose and how far it is from the target
    name = 'measure'

    def __init__(self, target, done):
        self.target = target  # x, y, yaw
        self.done = done
        self.samples = []

    def step(self, node, now):
        node.send(0.0, 0.0, 0.0)
        elapsed = now - self.start_time
        verified = node.verified_pose()
        if elapsed >= MEASURE[0] and verified not in (None, *self.samples[-1:]):
            self.samples.append(verified)
        if elapsed < MEASURE[1]:
            return False
        self.done(self.result(node.args))
        return True

    def result(self, a):
        if len(self.samples) < MEASURE_SAMPLES:
            return dict(reached=False)
        tx, ty, tyaw = self.target
        x, y = (statistics.median(s[i] for s in self.samples) for i in (0, 1))
        turn = statistics.median(normalize(s[2] - tyaw) for s in self.samples)
        sd = math.sqrt(statistics.mean((s[0] - x)**2 + (s[1] - y)**2 for s in self.samples))
        miss = math.hypot(x - tx, y - ty)
        return dict(reached=(miss <= a.position_tol and abs(turn) <= a.angle_tol
                             and sd <= MEASURE_SD),
                    x=round(x, 5), y=round(y, 5),
                    yaw_deg=round(math.degrees(normalize(tyaw + turn)), 3),
                    error_mm=round(1000 * miss, 2), yaw_error_deg=round(math.degrees(turn), 3),
                    sd_mm=round(1000 * sd, 3))


class Turn(Command):
    # rotate to absolute yaw, then back onto the spot (x, y) if the turn moved it
    name = 'turn'

    def __init__(self, target_yaw, spot=None, back=True, nudges=NUDGES):
        self.target_yaw = target_yaw
        self.spot = spot
        self.back = back
        self.nudges = nudges  # left
        self.nudging = False
        self.first = True  # no nudge yet
        self.logged = False
        self.offs = deque(maxlen=5)  # last vicon yaw errors

    def step(self, node, now):
        a = node.args
        elapsed = now - self.start_time
        x, y, yaw = node.pose()
        start_x, start_y = self.spot or self.start_pose[:2]
        start_yaw = self.start_pose[2]
        angle = normalize(self.target_yaw - start_yaw)

        if not self.logged:
            self.logged = True
            node.get_logger().info(
                f"turn cmd {math.degrees(angle):+.1f} deg "
                f"(start yaw {math.degrees(start_yaw):+.1f}) "
                f"-> target yaw {math.degrees(normalize(self.target_yaw)):+.1f} deg")

        profile = Profile(angle, a.turn_speed, HEADROOM * a.max_ang_accel)
        T = profile.duration
        if T <= 0:
            return True

        homing = elapsed >= T
        w_ff = angle * profile.velocity(elapsed)

        turned = normalize(yaw - start_yaw)
        expected = angle * profile.position(elapsed - LAG)
        error = normalize(expected - turned)

        # aims at half the tolerance
        w = w_ff + node.correct('turn', error, a.turn_speed, a.angle_tol / 2)
        kick = push(w, error, a.min_turn or 0.0, a.angle_tol)
        nudge = homing and abs(node.yaw_rate) < STILL and kick != w
        last = node.last_nudge
        if nudge and self.first and now - last < NUDGE_PAUSE:
            nudge = False
        if nudge and not self.nudging:
            if not self.nudges:
                node.get_logger().warning(f'turn residual {math.degrees(error):.2f} deg '
                                          f'after {NUDGES} nudges')
                node.send(0.0, 0.0, 0.0)
                return self.end(node, x, y, start_x, start_y)
            if self.first:
                self.first = False
                node.get_logger().info(f'first nudge {now - last:.1f} s after the last nudge')
            self.nudges -= 1
        if nudge:
            node.last_nudge = now
        self.nudging = nudge
        node.send(wz=kick if nudge else w, plan=(0.0, 0.0, w_ff))

        verified = node.verified_pose()
        if verified is not None:
            self.offs.append(normalize(self.target_yaw - verified[2]))
        off = statistics.median(self.offs) if len(self.offs) == self.offs.maxlen else math.pi
        if (homing and verified is not None and abs(node.yaw_rate) < STILL
                and abs(off) <= a.angle_tol):
            miss = math.hypot(start_x - verified[0], start_y - verified[1])
            node.get_logger().info(f"landed {math.degrees(off):+.2f} deg off, "
                                   f"{miss * 1000:.1f} mm from its spot, "
                                   f"{NUDGES - self.nudges} nudges")
            node.send(0.0, 0.0, 0.0)
            if miss > a.position_tol:
                self.go_back(node, start_x, start_y, miss)
            return True
        if homing and elapsed >= T + a.homing_timeout:
            node.get_logger().warning(f'turn residual {math.degrees(error):.2f} deg at timeout, '
                                      f'{NUDGES - self.nudges} nudges')
            return self.end(node, x, y, start_x, start_y)
        return False

    def end(self, node, x, y, start_x, start_y):
        miss = math.hypot(start_x - x, start_y - y)
        if miss > node.args.position_tol:
            self.go_back(node, start_x, start_y, miss)
        return True

    def go_back(self, node, x, y, miss):
        # back onto the spot then the heading
        if miss > SLIDE_MAX:
            node.abort(f'turn slid {miss:.2f} m off its spot, {NUDGES - self.nudges} nudges')
        elif self.back:
            node.plan.appendleft(Turn(self.target_yaw, (x, y), False, self.nudges))
            node.plan.appendleft(MoveTo(x, y, skip=False))


class MoveTo(Command):
    # straight line to a point in the world frame
    name = 'move_to'

    def __init__(self, target_x, target_y, retries=0, skip=True):
        self.target_x = target_x
        self.target_y = target_y
        self.retries = retries  # extra tries if not reached
        self.skip = skip        # not reached skips the point
        self.logged = False
        self.clock = 0.0          # [s] plan time, slows while the robot is behind
        self.last = None
        self.homing_since = None
        self.mark = None          # (time, progress) for the no progress check

    def step(self, node, now):
        a = node.args
        dt = 0.0 if self.last is None else now - self.last
        self.last = now
        x, y, yaw = node.pose()
        start_x, start_y, start_yaw = self.start_pose

        if not self.logged:
            self.logged = True
            node.get_logger().info(
                f"move_to ({start_x:+.3f}, {start_y:+.3f}) -> "
                f"({self.target_x:+.3f}, {self.target_y:+.3f})")
        dx = self.target_x - start_x
        dy = self.target_y - start_y
        profile = Profile(math.hypot(dx, dy), a.max_speed, HEADROOM * a.max_accel)
        T = profile.duration
        if T <= 0:
            return True

        d = math.hypot(dx, dy)
        pf = profile.position(self.clock - LAG)
        behind = ((start_x + dx * pf - x) * dx + (start_y + dy * pf - y) * dy) / d
        self.clock += dt * clamp((LAG_HOLD - behind) / (LAG_HOLD - LAG_FREE), 0.0, 1.0)
        homing = self.clock >= T
        if homing and self.homing_since is None:
            self.homing_since = now
        vf = profile.velocity(self.clock)
        pf = profile.position(self.clock - LAG)

        expected_x, expected_y = start_x + dx * pf, start_y + dy * pf
        err_x, err_y = expected_x - x, expected_y - y

        if math.hypot(err_x, err_y) > a.max_tracking_error:
            node.abort('move_to is too far off its path')
            return True

        vx_corr = node.correct('move_x', err_x, a.max_speed, a.position_tol)
        vy_corr = node.correct('move_y', err_y, a.max_speed, a.position_tol)

        vx_world = dx * vf + vx_corr
        vy_world = dy * vf + vy_corr
        vx_body, vy_body = world_to_body(vx_world, vy_world, yaw)
        heading_fix = heading_hold(node, normalize(start_yaw - yaw))
        verified = node.verified_pose()
        if not homing and verified is not None:  # vicon, odometry runs on with wheels in the air
            gone = ((verified[0] - start_x) * dx + (verified[1] - start_y) * dy) / d
            if self.mark is None or gone >= self.mark[1] + NO_PROGRESS[1]:
                self.mark = (now, gone)
            elif now - self.mark[0] > NO_PROGRESS[0]:
                node.abort('move_to makes no progress')
                return True
        if homing and verified is not None:  # vicon error odometry runs while wheels slip
            ex, ey = world_to_body(self.target_x - verified[0], self.target_y - verified[1],
                                   verified[2])
            fwd, side = (min(v, a.max_speed) for v in a.min_speed or (0.0, 0.0))
            vx_body = push(vx_body, ex, fwd, a.position_tol)
            vy_body = push(vy_body, ey, side, a.position_tol)

        node.send(vx_body, vy_body, heading_fix, (*world_to_body(dx * vf, dy * vf, yaw), 0.0))

        miss = None if verified is None else math.hypot(self.target_x - verified[0],
                                                       self.target_y - verified[1])
        if homing and miss is not None and abs(node.speed) < 0.02 and miss <= a.position_tol:
            node.get_logger().info(f'reached ({self.target_x:+.2f}, {self.target_y:+.2f}), '
                                   f'{miss * 1000:.1f} mm off')
            node.send(0.0, 0.0, 0.0)
            return True
        if homing and now - self.homing_since >= a.homing_timeout:
            residual = math.hypot(err_x, err_y)
            if self.retries > 0:
                node.get_logger().warning(f'move_to residual {residual:.3f}m at timeout, retrying')
                node.plan.appendleft(
                    MoveTo(self.target_x, self.target_y, self.retries - 1, self.skip))
            elif not self.skip:
                node.get_logger().warning(f'move_to residual {residual:.3f}m at timeout')
            else:
                node.get_logger().error(f'move_to residual {residual:.3f}m at timeout, skipped')
                node.skipped.append((self.target_x, self.target_y))
                while node.plan and not isinstance(node.plan[0], MoveTo):
                    node.plan.popleft().skip()
            return True
        return False
