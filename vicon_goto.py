# moves robot to points in vicon coordinates
# --point x y [yaw_deg] or --points-file, checked against --room
# --wait-for-points waits silent for {"tol": m, "points": [[x, y], ...]} on stdin
# --report prints the pose where the robot stopped as a json line at each point

import argparse
import json
import math
import sys
from motion_commands import MeasurePose, MoveTo, Turn, Wait
from motion_node import add_motion_arguments, friction_table, run_motion
from session import check_points


def make_point(numbers):
    # [x, y] / [x, y, yaw_deg] to (x, y, yaw in radians or None)
    x, y, *yaw = numbers
    if len(yaw) > 1:
        raise ValueError(numbers)
    return x, y, math.radians(yaw[0]) if yaw else None


def read_points_file(path):
    with open(path) as f:
        lines = [line.split('#')[0].replace(',', ' ').split() for line in f]
    return [make_point([float(n) for n in line]) for line in lines if line]


def build_goto_plan(args, home):
    if args.room:
        with open(args.room) as f:
            room = json.load(f)
        problems = check_points(home[:2], args.points, room, room.get('clearance', 0.5))
        args.min_speed = args.min_speed or room.get('min_speed')
        args.min_turn = args.min_turn or room.get('min_turn')
        args.soft_stop = args.soft_stop or room.get('soft_stop')
        args.friction = friction_table(args.friction or room.get('friction'))
        args.max_speed = min(args.max_speed, room.get('max_speed', args.max_speed))
        args.turn_speed = min(args.turn_speed, room.get('turn_speed', args.turn_speed))
        if problems:
            sys.exit('\n  ' + '\n  '.join(problems))
    plan, heading = [Wait(0.3)], home[2]
    for x, y, yaw in args.points:
        heading = heading if yaw is None else yaw  # no heading given so keep the last one
        plan += [MoveTo(x, y, args.retries), Turn(heading, (x, y))]
        plan += [MeasurePose((x, y, heading), report)] if args.report else []
        plan += [Wait(args.wait)]
    return plan


def report(result):
    print(json.dumps(result), flush=True)


def read_points_line(args, line):
    # gui target
    if not line.strip():
        raise SystemExit(0)  # gui closed
    target = json.loads(line)
    args.position_tol = float(target['tol'])
    args.points = [make_point([float(n) for n in point]) for point in target['points']]


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument('--point', type=float, nargs='+', action='append', default=[])
    p.add_argument('--points-file')
    p.add_argument('--wait-for-points', action='store_true')
    p.add_argument('--report', action='store_true')
    p.add_argument('--room')
    p.add_argument('--no-room-check', action='store_true')
    p.add_argument('--wait', type=float, default=5.0)  # [s] at each point
    p.add_argument('--retries', type=int, default=3)  # extra tries before skipping a point
    add_motion_arguments(p)
    args = p.parse_args()
    try:
        args.points = [make_point(numbers) for numbers in args.point]
        args.points += read_points_file(args.points_file) if args.points_file else []
    except ValueError:
        p.error('a point is x y or x y yaw_deg')
    if not args.points and not args.wait_for_points:
        p.error('give --point, --points-file or --wait-for-points')
    if not args.room and not args.no_room_check:
        p.error('give --room or --no-room-check')
    return args


def main():
    args = parse_args()
    sys.exit(run_motion(args, build_goto_plan, read_points_line if args.wait_for_points else None))


if __name__ == '__main__':
    main()
