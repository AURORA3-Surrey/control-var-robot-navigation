# measures on a grid, robot stands still while record() runs

from aurora3_client import Robot


def record(pose):
    # recording goes here
    print(f'recording at x={pose["x"]:.3f} y={pose["y"]:.3f}, {pose["error_mm"]} mm off')


robot = Robot('http://ROBOT_ADDRESS:8000')
points = [(x, y, 90) for x in (-1.0, 1.0) for y in (-2.0, 0.0, 1.0)]  # x, y, yaw_deg
problems = robot.check(points)
if problems:
    raise SystemExit('not accepted: ' + '; '.join(problems))
for point in points:
    pose = robot.goto(*point)
    if robot.stopped():  # before every recording
        raise SystemExit('stop was pressed')
    if pose['reached']:
        record(pose)
    else:
        print('not reached:', point, pose)
