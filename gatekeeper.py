# lets people on the local network move the robot from point to point over http
# python3 gatekeeper.py --room room.json --allow 10.0.0.5

import argparse
import copy
import csv
import io
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from session import check_session, describe, parse_session

HERE = os.path.dirname(os.path.abspath(__file__))
COLUMNS = ['label', 'x', 'y', 'yaw_deg', 'wait_s']
TOLERANCE = 0.005  # [m]


def code_version():
    # commit of this code
    try:
        return subprocess.run(['git', '-C', HERE, 'describe', '--always', '--dirty'],
                              timeout=0.5, capture_output=True, text=True, errors='replace',
                              check=True).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return 'unknown'


class Refused(Exception):
    def __init__(self, code, *problems):
        super().__init__(*problems)
        self.code = code
        self.problems = list(problems)


class Gate:
    # one vicon_goto.py is kept started and waiting, each point uses one

    def __init__(self, room_path, room, folder, runner, yaw_file):
        self.command = [sys.executable, runner, '--wait-for-points', '--report', '--wait', '0',
                        '--room', room_path]
        self.room = room
        self.folder = folder
        self.yaw_file = yaw_file
        self.lock = threading.Lock()
        self.closed = self.moving = self.stop_sent = False
        self.stopped_at = None  # stop pressed while not moving
        self.target = self.last = None
        self.spawn()

    def say(self, text):
        print(time.strftime('%H:%M:%S'), text, flush=True)

    def spawn(self):
        self.started = time.time()
        self.version = code_version()
        self.log = os.path.join(self.folder, time.strftime('%Y%m%d.log'))
        with open(self.log, 'a') as log:
            self.log_start = log.tell()
            self.proc = subprocess.Popen(self.command, stdin=subprocess.PIPE,
                                         stdout=subprocess.PIPE, stderr=log, text=True,
                                         errors='replace', start_new_session=True)

    def usable(self):
        calibrated = os.path.getmtime(self.yaw_file) if os.path.exists(self.yaw_file) else 0
        return (self.proc.poll() is None and self.started > calibrated
                and time.localtime(self.started)[:3] == time.localtime()[:3])

    def status(self):
        with self.lock:
            return copy.deepcopy(dict(state='moving' if self.moving else 'idle',
                                      target=self.target, last=self.last, stopped=self.stopped_at))

    def check(self, rows):
        if not (isinstance(rows, list) and all(isinstance(row, dict) for row in rows)):
            return [], ['points must be a list of objects with x, y and yaw_deg']
        text = io.StringIO()
        writer = csv.writer(text)
        writer.writerow(COLUMNS)
        writer.writerows([('' if row.get(c) is None else row[c]) for c in COLUMNS[:-1]] + [0]
                         for row in rows)
        points, problems = parse_session(io.StringIO(text.getvalue()))
        problems = problems or [f'point {p.label}: yaw_deg is needed, -360 to 360' for p in points
                                if p.yaw is None or abs(p.yaw) > 2 * math.pi]
        return points, problems or check_session(points, self.room)

    def goto(self, row, source):
        # returns when the robot has stopped, with its pose
        points, problems = self.check([row])
        if problems:
            raise Refused(400, *problems)
        target = {k: float(row[k]) for k in ('x', 'y', 'yaw_deg')}
        self.say(f'{source} to {target}')
        with self.lock:
            if self.closed:
                raise Refused(403, 'shutting down')
            if self.moving:
                raise Refused(409, 'the robot is moving')
            if self.stopped_at:
                at, self.stopped_at = self.stopped_at, None
                raise Refused(409, f'stop was pressed at {at}, call again to go')
            if not self.usable():
                self.proc.kill()
                self.proc.wait()
                self.spawn()
            self.moving, self.stop_sent, self.target = True, False, target
            proc, log, log_start = self.proc, self.log, self.log_start
            version = self.version
        try:
            reply = self.last = dict(self.follow(proc, log, log_start, target), version=version)
            with open(os.path.join(self.folder, time.strftime('%Y%m%d.jsonl')), 'a') as f:
                f.write(json.dumps(dict(reply, source=source)) + '\n')
        finally:
            with self.lock:
                self.moving = False
                if not self.closed:
                    self.spawn()
        self.say(f'stopped {reply.get("error_mm")} mm off, reached: {reply["reached"]}')
        return reply

    def follow(self, proc, log, log_start, target):
        # gives the waiting program its point and reads it until it ends
        reply, other = dict(reached=False), []
        try:
            proc.stdin.write(json.dumps(dict(tol=TOLERANCE, points=[list(target.values())])) + '\n')
            proc.stdin.flush()
        except OSError:
            pass
        for line in proc.stdout:
            try:
                reply.update(json.loads(line))
            except (ValueError, TypeError):
                other.append(line.strip())
        code = proc.wait()
        with open(log, errors='replace') as f:
            f.seek(log_start)
            tail = f.read().splitlines()[-5:]
        reply.update(target=target, time=time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
                     aborted=code not in (0, 2) or self.stop_sent)
        reply['messages'] = [] if reply['reached'] and not reply['aborted'] else other[-5:] + tail
        return reply

    def stop(self):
        with self.lock:
            if not self.moving or self.proc.poll() is not None:  # not moving
                self.stopped_at = time.strftime('%H:%M:%S')
            elif not self.stop_sent:
                self.stop_sent = True
                self.proc.send_signal(signal.SIGINT)
            return self.moving

    def close(self):
        with self.lock:
            self.closed = True
        self.stop()
        for _ in range(200):
            if not self.moving:
                break
            time.sleep(0.1)
        self.proc.kill()


def make_handler(gate, allowed):
    class Handler(BaseHTTPRequestHandler):
        timeout = 10

        def reply(self, code, body):
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == '/status':
                self.reply(200, gate.status())
            elif self.path == '/room':
                self.reply(200, {k: gate.room[k] for k in ('x', 'y', 'keep_out', 'clearance')
                                 if k in gate.room})
            else:
                self.reply(404, {'problems': ['unknown path']})

        def do_POST(self):
            moving = self.path == '/stop' and gate.stop()
            try:
                size = int(self.headers.get('Content-Length') or 0)
                if not 0 <= size <= 1000000:
                    raise Refused(413, 'request is too large')
                body = json.loads(self.rfile.read(size) or b'{}')
                if not isinstance(body, dict):
                    raise ValueError
                self.reply(200, dict(moving=moving) if self.path == '/stop' else self.act(body))
            except ConnectionError:
                pass  # move is in /status
            except ValueError:
                self.reply(400, {'problems': ['body must be json']})
            except Refused as refused:
                self.reply(refused.code, {'problems': refused.problems})
            except Exception as error:  # robot may have moved
                self.reply(500, {'problems': [f'gatekeeper failed: {error!r}']})

        def act(self, body):
            source = self.client_address[0]
            if self.path == '/goto':
                if source not in allowed:
                    raise Refused(403, f'{source} may not move the robot, ask staff (--allow)')
                return gate.goto(body, source)
            if self.path == '/check':  # one point or a list
                points, problems = gate.check(body.get('points', [body]))
                return dict(ok=not problems, problems=problems,
                            summary='' if problems else describe(points, gate.room))
            raise Refused(404, 'unknown path')

        def log_message(self, *args):
            pass

    return Handler


def raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--room', required=True)
    p.add_argument('--allow', nargs='*', default=[])  # addresses that may move the robot
    p.add_argument('--port', type=int, default=8000)
    p.add_argument('--folder', default=os.path.expanduser('~/aurora3_sessions'))  # logs
    p.add_argument('--runner', default=os.path.join(HERE, 'vicon_goto.py'))
    args = p.parse_args()
    with open(args.room) as f:
        room = json.load(f)
    if not {'x', 'y', 'max_speed', 'turn_speed'} <= set(room):
        p.error('room file needs x, y, max_speed and turn_speed')
    os.makedirs(args.folder, exist_ok=True)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, raise_keyboard_interrupt)

    gate = Gate(args.room, room, args.folder, args.runner,
                os.path.join(HERE, 'vicon_yaw_offset.json'))
    server = ThreadingHTTPServer(('', args.port),
                                 make_handler(gate, {'127.0.0.1', *args.allow}))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    gate.say(f'port {args.port}, {args.allow or "only this computer"} may move the robot, '
             f'Ctrl-C to stop')
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        gate.close()
        server.shutdown()


if __name__ == '__main__':
    main()
