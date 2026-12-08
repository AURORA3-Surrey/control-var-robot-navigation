# top-down room view, click to send the robot to a specific point (runs vicon_goto.py)

import argparse
import ctypes
import json
import math
import os
import shlex
import signal
import subprocess
import sys
import threading
import time
from collections import deque
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFontMetrics, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (QApplication, QBoxLayout, QCheckBox, QHBoxLayout, QLabel, QPushButton,
                             QSpinBox, QVBoxLayout, QWidget)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_utils import (add_yaw_offset_arguments, init_ros, normalize, resolve_yaw_offset,
                       yaw_from_quaternion)
from session import check_points

MARGIN = 0.15  # [m] around the room
TEXT = 40      # text lines per window height (or 0.6 width)
PRECISE, ROUGH = 0.005, 0.02  # [m] position tolerance, precise on/off
RESPAWN = 5.0  # [s] least time between starting waiting vicon_goto.py programs


class RoomView(QWidget):
    # draws room, keep-out boxes, trail, path, targets, robot and its ghost
    def __init__(self, gui):
        super().__init__()
        self.gui = gui
        (x0, x1), (y0, y1) = gui.room['x'], gui.room['y']
        self.x0, self.y1 = x0 - MARGIN, y1 + MARGIN  # top left corner
        self.w, self.h = x1 - x0 + 2 * MARGIN, y1 - y0 + 2 * MARGIN
        self.scale, self.left, self.top = 1.0, 0.0, 0.0
        self.setMinimumSize(200, 200)
        self.setMouseTracking(True)

    def resizeEvent(self, event):  # room as big as allowed
        self.scale = min(self.width() / self.w, self.height() / self.h)  # [px/m]
        self.left = (self.width() - self.w * self.scale) / 2
        self.top = (self.height() - self.h * self.scale) / 2

    def to_screen(self, x, y):
        return QPointF(self.left + (x - self.x0) * self.scale,
                       self.top + (self.y1 - y) * self.scale)

    def to_room(self, event):
        return (self.x0 + (event.x() - self.left) / self.scale,
                self.y1 - (event.y() - self.top) / self.scale)

    def box(self, x0, y0, x1, y1):
        return QRectF(self.to_screen(x0, y0), self.to_screen(x1, y1)).normalized()

    def mouseMoveEvent(self, event):
        self.gui.cursor = self.to_room(event)

    def mousePressEvent(self, event):  # click: go there, shift-click: add to the path
        if event.button() != Qt.LeftButton:
            return
        point = self.gui.with_heading(*self.to_room(event))
        if event.modifiers() & Qt.ShiftModifier:
            self.gui.path.append(point)
        else:
            self.gui.go_to([point])

    def paint_heading(self, p, x, y, *heading):
        if heading:
            yaw, pen = math.radians(heading[0]), QPen(p.pen().color(), 3)
            p.save()
            p.setPen(pen)
            p.drawLine(self.to_screen(x, y),
                       self.to_screen(x + 0.3 * math.cos(yaw), y + 0.3 * math.sin(yaw)))
            p.restore()

    def paintEvent(self, event):
        gui, p = self.gui, QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        (x0, x1), (y0, y1), c = gui.room['x'], gui.room['y'], gui.clearance
        p.fillRect(self.box(x0, y0, x1, y1), Qt.white)
        p.fillRect(self.box(x0 + c, y0 + c, x1 - c, y1 - c), QColor('#eef3fe'))  # reachable
        p.setPen(QColor('#dde5f5'))
        for x in range(math.ceil(x0), math.floor(x1) + 1):  # 1 m grid
            p.drawLine(self.to_screen(x, y0), self.to_screen(x, y1))
        for y in range(math.ceil(y0), math.floor(y1) + 1):
            p.drawLine(self.to_screen(x0, y), self.to_screen(x1, y))
        p.setPen(QPen(Qt.black, 3))
        p.drawRect(self.box(x0, y0, x1, y1))
        p.setPen(Qt.gray)
        o = self.to_screen(0, 0)  # vicon origin
        p.drawLine(o - QPointF(6, 0), o + QPointF(6, 0))
        p.drawLine(o - QPointF(0, 6), o + QPointF(0, 6))
        p.setBrush(QColor(128, 128, 128, 70))  # transparency
        for keep_out in gui.room.get('keep_out', []):
            p.drawRect(self.box(*keep_out))
        if (bx := gui.room.get('boundary_x')) is not None:
            p.setPen(QPen(QColor('#f08c1e'), 3, Qt.DashLine))
            p.drawLine(self.to_screen(bx, y0), self.to_screen(bx, y1))
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor('#9db5f5'), 2))  # where the robot went
        p.drawPolyline(QPolygonF([self.to_screen(x, y) for x, y in gui.trail]))
        p.setPen(QPen(Qt.darkGray, 1, Qt.DashLine))
        path = [self.to_screen(x, y) for x, y, *_ in gui.path]
        p.drawPolyline(QPolygonF(path))
        for i, point in enumerate(path, 1):
            p.drawText(point + QPointF(6, -6), str(i))
            p.drawEllipse(point, self.scale * 0.05, self.scale * 0.05)
        for point in gui.path:
            self.paint_heading(p, *point)
        if gui.ghost.isChecked() and gui.anchor:
            self.paint_robot(p, gui.odometry_pose(), QPen(QColor('#c8321e'), 2), Qt.NoBrush)
        if gui.pose:
            self.paint_robot(p, gui.pose, Qt.NoPen, QColor('#356ef0'))
        target = QPen(QColor('#f1b53d'), 3)  # on top so turn on the spot shows
        for x, y, *heading in gui.targets:
            p.setPen(target)
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(self.to_screen(x, y), self.scale * 0.1, self.scale * 0.1)
            if heading:  # robot outline as it should end
                self.paint_robot(p, (x, y, math.radians(heading[0])), target, Qt.NoBrush)

    def paint_robot(self, p, pose, pen, brush):
        x, y, yaw = pose
        length, width = (side * self.scale for side in self.gui.robot_size)
        p.save()
        p.translate(self.to_screen(x, y))
        p.rotate(-math.degrees(yaw))  # screen y points down
        p.setPen(pen)
        p.setBrush(brush)
        p.drawRect(QRectF(-length / 2, -width / 2, length, width))
        p.setBrush(QColor('#f1b53d'))
        p.drawEllipse(QPointF(length / 4, 0), width / 9, width / 9)  # robot front
        p.restore()


class RoomGui(QWidget):

    def __init__(self, room, robot_size, start_goto):
        super().__init__()
        self.room, self.robot_size, self.start_goto = room, robot_size, start_goto
        self.clearance = room.get('clearance', 0.5)
        self.pose = self.cursor = self.proc = None  # pose (x, y, yaw)
        self.reached = self.lap = 0  # points reached in this move, laps of the loop
        self.reached_text = None
        self.stopped = self.looping = self.turning = False
        self.odom = self.anchor = None  # odometry pose, (vicon, odometry) at the start
        self.targets, self.path = [], []  # points being driven, path being drawn
        self.trail = deque(maxlen=750)  # 30 s at 25 Hz
        self.view = RoomView(self)
        self.status = QLabel()
        self.coordinates = QLabel()
        self.next = QLabel()
        self.next.setStyleSheet('color: blue')
        self.home = QPushButton('Go home', clicked=lambda: self.go_to([room.get('home', (0, 0))]))
        self.go_path = QPushButton('Go path', clicked=lambda: self.go_to(self.path))
        self.clear = QPushButton('Clear path', clicked=self.path.clear)
        self.loop = QCheckBox('Loop the path')
        self.ghost = QCheckBox('Odometry ghost')
        self.stop_button = QPushButton('Stop', clicked=self.stop)
        self.precise = QCheckBox(f'Precise: {PRECISE * 1000:.0f} mm (off: {ROUGH * 1000:.0f} mm)',
                                 checked=True)
        self.use_heading = QCheckBox('Heading')  # off: keep the heading
        self.heading = QSpinBox(minimum=-180, maximum=180, suffix=' deg', wrapping=True,
                                buttonSymbols=QSpinBox.NoButtons)  # type or -+
        self.minus = QPushButton('-', autoRepeat=True, clicked=lambda: self.heading.stepBy(-1))
        self.plus = QPushButton('+', autoRepeat=True, clicked=lambda: self.heading.stepBy(1))
        self.turn = QPushButton('Turn', clicked=lambda: self.go_to(
            [self.with_heading(*self.pose[:2], always=True)] if self.pose else [], turn=True))
        heading_row = QHBoxLayout()
        for widget in (self.use_heading, self.minus, self.heading, self.plus, self.turn):
            heading_row.addWidget(widget)
        self.status.setWordWrap(True)
        panel = QVBoxLayout()
        panel.addStretch()  # centred top to bottom
        above = (self.next, self.coordinates, self.home, self.stop_button, self.go_path,
                 self.clear)
        below = (self.loop, self.precise, self.ghost)
        for widget in (self.status, *above):
            panel.addWidget(widget)
        panel.addLayout(heading_row)
        for widget in below:
            panel.addWidget(widget)
        self.controls = (*above, self.use_heading, self.minus, self.heading, self.plus, self.turn,
                         *below)
        panel.addStretch()
        self.split = QBoxLayout(QBoxLayout.LeftToRight, self)
        self.split.addStretch()
        self.split.addWidget(self.view, 1)
        self.split.addLayout(panel)
        self.split.addStretch()
        self.setWindowTitle('room')
        self.say('click to send the robot, shift-click to draw a path')
        self.refresh()

    def resizeEvent(self, event):
        w, h = self.width(), self.height()
        aspect = self.view.w / self.view.h
        if w > h:
            self.split.setDirection(QBoxLayout.LeftToRight)
            self.view.setMaximumSize(round(h * aspect), h)
            self.status.setMaximumWidth(round(w * 0.3))
        else:
            self.split.setDirection(QBoxLayout.TopToBottom)
            self.view.setMaximumSize(w, round(w / aspect))
            self.status.setMaximumWidth(w)
        size = max(8, round(min(h, w * 0.6) / TEXT))
        if self.font().pointSize() != size:
            font = self.font()
            font.setPointSize(size)
            self.setFont(font)
            for widget in self.controls:
                widget.setFont(font)
            font.setBold(True)
            font.setPointSize(round(size * 1.3))
            self.status.setFont(font)
            box = round(QFontMetrics(font).height() * 0.6)
            self.setStyleSheet(
                f'QCheckBox::indicator {{ width: {box}px; height: {box}px;'
                ' border: 2px solid gray; background: white }'
                ' QCheckBox::indicator:checked { background: #356ef0 }'
                f' QPushButton {{ padding: {box // 2}px }}')

    def keyPressEvent(self, event):  # f11 full screen, esc to leave
        if event.key() == Qt.Key_F11:
            self.setWindowState(self.windowState() ^ Qt.WindowFullScreen)
        elif event.key() == Qt.Key_Escape:
            self.showNormal()

    def say(self, text, colour='black'):
        self.status.setText(text)
        self.status.setStyleSheet(f'color: {colour}')

    def with_heading(self, x, y, always=False):
        # heading 0 deg faces +x (east), 90 deg +y (north)
        if always or self.use_heading.isChecked():
            return x, y, self.heading.value()
        return x, y

    def go_to(self, points, lap=False, turn=False):
        if self.proc:
            self.say(f'still {"turning" if self.turning else "moving"}, wait or press Stop', 'red')
        elif not self.pose:
            self.say('no vicon pose yet', 'red')
        elif not points:
            self.say('shift-click to draw a path first', 'red')
        elif problems := check_points(self.pose[:2], [(x, y, None) for x, y, *_ in points],
                                      self.room, self.clearance):
            self.say(f'refused: {problems[0]}', 'red')
        else:
            self.targets, self.stopped, self.turning = list(points), False, turn
            self.looping = points is self.path  # loop only the drawn path
            if not lap:
                self.trail.clear()  # this move only
            if not (lap and self.anchor):  # ghost drifts lap after lap
                self.anchor = self.odom and (self.pose, self.odom)
            tol = PRECISE if self.precise.isChecked() else ROUGH
            self.proc, self.log = self.start_goto(self.targets, tol)
            self.reached, self.lap = 0, self.lap + 1 if lap else 1
            self.reached_text = None
            x, y = points[-1][:2]
            if turn:
                self.say(f'turning to {points[-1][2]:+d} deg', 'blue')
            elif not lap:
                self.say(f'moving to ({x:+.2f}, {y:+.2f}), {len(points)} point(s)', 'blue')

    def odometry_pose(self):
        # where wheel odometry puts the robot
        (vx, vy, vyaw), (ox, oy, oyaw) = self.anchor
        x, y, yaw = self.odom
        dx, dy, turn = x - ox, y - oy, vyaw - oyaw
        c, s = math.cos(turn), math.sin(turn)
        return vx + c * dx - s * dy, vy + s * dx + c * dy, yaw + turn

    def stop(self):
        if self.proc and not self.stopped:
            self.proc.terminate()  # robot side gets SIGHUP and stops
            self.stopped, self.looping = True, False
            self.say('stopping', 'blue')

    def refresh(self):
        reached = []
        for line in self.log if self.proc else []:
            if ']: reached' in line:
                text = line.split(']: ')[-1]
                if reached and text.split(',')[:2] == reached[-1].split(',')[:2]:
                    reached[-1] = text
                else:
                    reached.append(text)
        if reached and reached[-1] != self.reached_text:  # a point of the path reached
            self.reached, self.reached_text = len(reached), reached[-1]
            if len(self.targets) > 1 and not self.turning:
                self.say(f'point {self.reached} reached, {reached[-1].split(", ")[-1]}', 'green')
        if self.proc and self.proc.poll() is not None and not self.proc.reader.is_alive():
            lines = self.log or ['']
            why = next((line for line in reversed(lines) if 'ERROR' in line), lines[-1])
            if self.proc.returncode == 0:
                target = self.targets[-1]
                miss = math.dist(target[:2], self.pose[:2]) * 1000
                off = '' if len(target) < 3 else (
                    f', {abs(math.degrees(normalize(self.pose[2] - math.radians(target[2])))):.1f}'
                    ' deg off')
                if self.turning:
                    self.say(f'turned to {target[2]:+d} deg{off}, {miss:.1f} mm from its spot',
                             'green')
                else:
                    self.say(f'arrived, {miss:.1f} mm from the target{off}', 'green')
            elif self.stopped:
                self.say('stop sent', 'red')
            else:
                self.say(f'not arrived: {why.split("]: ")[-1][:90]}', 'red')
            again = self.looping and self.loop.isChecked() and self.proc.returncode == 0
            self.proc, self.targets = None, []
            if again and self.path:
                self.go_to(self.path, lap=True)
        if self.proc and not self.turning and self.reached < len(self.targets):
            lap = f'lap {self.lap}, ' if self.looping else ''
            self.next.setText(f'{lap}next: point {self.reached + 1} of {len(self.targets)}')
        else:
            self.next.setText(' ')
        text = ''
        if self.pose:
            self.trail.append(self.pose[:2])
            x, y, yaw = self.pose
            text += f'robot ({x:+.2f}, {y:+.2f}) {math.degrees(yaw):+.0f} deg'
        if self.cursor:
            text += f'    cursor ({self.cursor[0]:+.2f}, {self.cursor[1]:+.2f})'
        self.coordinates.setText(text)
        self.home.setEnabled(not self.proc)
        self.go_path.setEnabled(not self.proc)
        self.stop_button.setEnabled(bool(self.proc))
        self.view.update()

    def closeEvent(self, event):
        self.stop()
        event.accept()


def goto_command(args):
    # vicon_goto.py on the robot with the room file of the same name and its yaw calibration,
    # it takes /tmp/vicon_goto.lock when the points come
    goto = ['python3', 'vicon_goto.py',
            '--wait', '0', '--wait-for-points',
            '--room', os.path.basename(args.room), '--vicon-topic', args.vicon_topic,
            *shlex.split(args.goto_args)]
    remote = f'cd aurora3-nav && exec env RCUTILS_COLORIZED_OUTPUT=0 {shlex.join(goto)}'
    return ['ssh', '-tt', '-o', 'BatchMode=yes', '-o', 'LogLevel=ERROR', args.robot,
            'bash', '-ic', shlex.quote(remote)]


def die_with_gui():
    ctypes.CDLL(None).prctl(1, signal.SIGTERM)


def die_with_gui_windows():
    from ctypes import wintypes
    k32 = ctypes.WinDLL('kernel32', use_last_error=True)
    k32.CreateJobObjectW.restype = k32.GetCurrentProcess.restype = wintypes.HANDLE
    k32.SetInformationJobObject.argtypes = (wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p,
                                            wintypes.DWORD)
    k32.AssignProcessToJobObject.argtypes = (wintypes.HANDLE, wintypes.HANDLE)
    job = k32.CreateJobObjectW(None, None)
    limits = (ctypes.c_uint32 * 36)()  # JOBOBJECT_EXTENDED_LIMIT_INFORMATION (64 bit)
    limits[4] = 0x2000  # LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
    if not (job and k32.SetInformationJobObject(job, 9, limits, ctypes.sizeof(limits))
            and k32.AssignProcessToJobObject(job, k32.GetCurrentProcess())):
        raise ctypes.WinError(ctypes.get_last_error())


class Launcher:
    # keeps one vicon_goto.py started and waiting ready for next click

    def __init__(self, args):
        self.args, self.ready, self.since = args, None, -math.inf

    def spawn(self):
        self.since = time.monotonic()
        proc = subprocess.Popen(goto_command(self.args), stdin=subprocess.PIPE,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0),
                                preexec_fn=die_with_gui if sys.platform == 'linux' else None)
        log = []

        def read():
            for line in proc.stdout:
                log.append(line.rstrip())
        proc.reader = threading.Thread(target=read, daemon=True)
        proc.reader.start()
        return proc, log

    def prepare(self):
        # a new one if none waits, also after one died waiting
        dead = self.ready is None or self.ready[0].poll() is not None
        if dead and time.monotonic() - self.since > RESPAWN:
            self.ready = self.spawn()

    def __call__(self, points, tol):
        line = json.dumps({'tol': tol, 'points': [list(p) for p in points]}) + '\n'
        ready, self.ready = self.ready, None
        if not ready or ready[0].poll() is not None:
            ready = self.spawn()
        for attempt in (ready, None):
            proc, log = attempt or self.spawn()
            try:
                proc.stdin.write(line)
                proc.stdin.flush()
                return proc, log
            except OSError:  # it ended just now
                continue
        raise OSError('cannot start vicon_goto.py')

    def close(self):
        if self.ready:
            self.ready[0].terminate()


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument('--room', required=True)
    p.add_argument('--vicon-topic', default='/vicon/Dingo/Dingo')
    p.add_argument('--odom-topic', default='/do150_0092/platform/odom')
    p.add_argument('--robot-size', type=float, nargs=2, default=(0.686, 0.517))
    p.add_argument('--goto-args', default='')
    p.add_argument('--full-screen', action='store_true')
    p.add_argument('--robot', default='robot@cpr-do150-0092.surrey.ac.uk')
    add_yaw_offset_arguments(p, '--vicon-yaw-offset-deg')
    return p.parse_args()


def main():
    args = parse_args()
    if sys.platform == 'win32':
        die_with_gui_windows()
    with open(args.room) as f:
        room = json.load(f)
    init_ros()
    node = Node('room_gui')
    # fetch calibration from robot
    subprocess.run(['scp', '-q', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3',
                    f'{args.robot}:aurora3-nav/vicon_yaw_offset.json', args.yaw_offset_file])
    offset = math.radians(resolve_yaw_offset(node, args, args.vicon_yaw_offset_deg))
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    app = QApplication(sys.argv[:1])
    signal.signal(signal.SIGINT, signal.SIG_DFL)  # ctrl-c closes

    launcher = Launcher(args)
    gui = RoomGui(room, args.robot_size, launcher)

    def on_vicon(msg):
        q = msg.pose.orientation
        if abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) < 0.01:
            yaw = normalize(yaw_from_quaternion(q) + offset)
            gui.pose = (msg.pose.position.x, msg.pose.position.y, yaw)

    node.create_subscription(PoseStamped, args.vicon_topic, on_vicon, qos_profile_sensor_data)

    def on_odom(msg):
        pose = msg.pose.pose
        gui.odom = (pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation))

    node.create_subscription(Odometry, args.odom_topic, on_odom, qos_profile_sensor_data)

    def tick():
        rclpy.spin_once(node, timeout_sec=0)
        gui.refresh()
        launcher.prepare()  # the next one waits silent

    timer = QTimer(timeout=tick)
    timer.start(40)
    if args.full_screen:
        gui.showFullScreen()
    else:
        gui.showMaximized()
    app.exec_()
    launcher.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
