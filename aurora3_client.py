# moves the robot from a script
# r = Robot('http://ROBOT_ADDRESS:8000').goto(x, y, yaw_deg)

import json
import urllib.error
import urllib.request

MOVE_TIMEOUT = 900.0  # [s] longest move with its retries


class Refused(Exception):
    # nothing moved
    def __init__(self, problems):
        super().__init__('; '.join(problems))
        self.problems = problems


class Aborted(Exception):
    # stopped on the way
    def __init__(self, reply):
        super().__init__('; '.join(reply['messages']) or 'stopped')
        self.reply = reply


class Robot:

    def __init__(self, url, timeout=10.0):
        self.url = url.rstrip('/')
        self.timeout = timeout

    def call(self, path, body=None, timeout=None):
        request = urllib.request.Request(
            self.url + path, data=None if body is None else json.dumps(body).encode(),
            headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(request, timeout=timeout or self.timeout) as response:
                return json.load(response)
        except urllib.error.HTTPError as error:
            if error.code == 500:
                raise  # may have moved
            raise Refused(json.load(error).get('problems', [str(error)])) from None

    def room(self):
        return self.call('/room')

    def status(self):
        return self.call('/status')

    def stop(self):
        self.call('/stop', {})

    def stopped(self):
        # true if stop was pressed while the robot was not moving
        return bool(self.status()['stopped'])

    def check(self, points):
        # (x, y, yaw_deg) of each point, returns problems, empty if all ok
        return self.call('/check', {'points': [dict(zip(('x', 'y', 'yaw_deg'), p))
                                               for p in points]})['problems']

    def goto(self, x, y, yaw_deg):
        # returns when the robot has stopped:
        # reached, x, y, yaw_deg, error_mm, yaw_error_deg, sd_mm, version
        # reached is false if it stopped more than 5 mm or 0.5 deg off
        target = dict(x=float(x), y=float(y), yaw_deg=float(yaw_deg))
        try:
            reply = self.call('/goto', target, MOVE_TIMEOUT)
        except Refused:
            raise
        except BaseException:  # ctrl-c or no connection
            self.stop()
            raise
        if reply['aborted']:
            raise Aborted(reply)
        return reply
