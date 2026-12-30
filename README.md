# robot-navigation (variable-acoustics-room)

Scripts for robot motion control, ROS 2 communication, and navigation.

## Scripts

- `vicon_yaw_calibration.py` drives a short line forward and back, saves `vicon_yaw_offset.json`.<br>
  Run it once a day before using Vicon.
- `demo/grid.py` runs on a grid using the Vicon pose. It won't start without a yaw calibration from the same day.<br>
  `--help` lists the flags to skip that.
- `odom_check.py` compares odometry with Vicon while you move the robot by hand.
- `demo/grid_loop.sh` loops `demo/grid.py` for demos.
- `demo/precision_repeat.csv` comes to (0, 0) from 8 sides, `demo/precision_plot.py` plots where
  the robot stopped (needs python3-matplotlib):<br>
  `python3 run_session.py demo/precision_repeat.csv --room room.json --results repeat.csv`<br>
  `python3 demo/precision_plot.py repeat.csv T 5` (labels starting with T, 5 mm circle).
- Live plots: install `ros-jazzy-plotjuggler-ros`, then `ros2 run plotjuggler plotjuggler`.
- `vicon_goto.py` moves the robot to points given in Vicon coordinates (`--point x y [yaw_deg]` or `--points-file`)<br>
  after checking them against `room.json`. Needs a yaw calibration from the same day.
  Without `yaw_deg` the robot keeps its heading, it turns back to it on arrival.
  A new program stands still for its first 7s (while ROS connects, sending can stall 0.3 s).<br>
  Only one program on the robot moves it at a time, a second one refuses (programs on another computer are not covered).<br>
  `--report` ends with a json line: the Vicon pose where the robot stopped and how far off it is.
- `room.json` has room limits in Vicon coordinates and the speeds for sessions.<br>
  `min_speed` (forward, sideways) is the least speed near a point, below it the wheels stall on the carpet.<br>
  `soft_stop` (deceleration, jerk, angular deceleration) ramps every stop, without it stops are instant.<br>
  `friction` `{"x": [k, d, v_s], "y": [...], "z": [...]}` adds `(k - 1) v + d tanh(v / v_s)` to each body axis
  while the plan moves (v is the plan speed), without it none. With it the x-y speed is capped at 0.24 m/s.
  A keep-out box is `[x0, y0, x1, y1]`, two opposite corners in metres. To measure one, push the robot against the
  obstacle, use `ros2 topic echo --once --field pose.position /vicon/Dingo/Dingo` and add 0.259 m (side) 0.343 m (front).
- `room_demo.json` is the open day room with only west half available (`keep_out` boxes for the east half and the
  entrance), `keep_out_clearance` 0 lets the robot's centre go up to the grey boxes, `boundary_x` draws dashed line.
- `check_session.py` checks a session file (csv of points, `label,x,y,yaw_deg,wait_s`) against `room.json`.
  Format described at beginning of `session.py`.
- `run_session.py` runs a session file and writes a results csv with the Vicon pose where the robot stopped.<br>
  A point is `reached` if position and heading are within tolerance and the robot was still, else `off_target`.<br>
  `--trigger enter` waits for Enter at each point.
- `gatekeeper.py` runs on the robot and lets scripts on the local network move it over HTTP.<br>
  `aurora3_client.py` is its Python client, `examples/measure_grid.py` an example. See the next section.
- `examples/session_template.csv` is a session file for `run_session.py`.
- `room_gui.py` top-down room view, click to send the robot to a specific point.<br>
  Heading (ticked) sets the angle the robot faces, typed or using the buttons (0 east, 90 north).<br>
  Turn rotates the robot on the spot to that angle and shows how many degrees off it ended.<br>
  Shift-click draws a path, Go path drives it, Loop repeats it until Stop. Each point reached shows
  how far off it stopped.<br>
  Odometry ghost draws where the wheel odometry puts the robot, Precise sets the arrival tolerance.<br>
  Runs `vicon_goto.py` on the robot over ssh (key: `ssh-copy-id robot@cpr-do150-0092.surrey.ac.uk`), with the robot's
  `room.json` and yaw calibration. Keeps one started and waiting, so the robot moves as soon as you click.<br>
  Takes the robot's `vicon_yaw_offset.json` at start for the drawn heading.
- `environment.yml` conda environment to run the GUI and ROS scripts off the robot.
- `emergencystop.py` stops a move started through `gatekeeper.py` (soft stop), then sends zero velocity<br>
  and switches motor power off (`--keep-motors-on` leaves it on). Without ROS it only does the soft stop.<br>
  If the robot was moving, the script that moved it ends.<br>
  If not, the script carries on (sweeps, panels) until its next `goto`, which is refused and ends it.<br>
  It can end sooner by checking `robot.stopped()`. Ctrl-C in the script ends it at once.<br>
  Needs the network (`--gatekeeper http://ADDRESS:8000` if the name is not found).
- `vicon/connection_check.py` checks the Vicon connection.
- `config` ssh config entry for the robot (`ssh dingo`).

## Move the robot from your own script

### Researchers

Copy `aurora3_client.py` next to your script. Give staff your computer's IP address,
they start the robot side and give you `ROBOT_ADDRESS`.

```python
from aurora3_client import Robot

robot = Robot('http://ROBOT_ADDRESS:8000')
pose = robot.goto(1.0, 0.5, 90)  # x, y in metres, yaw in degrees
if pose['reached']:              # within 5 mm and 0.5 deg, not moving
    record(pose)                 # your code
```

- (0, 0) is the centre of the room, `x` points east, `y` north. Yaw is counter-clockwise from `x` (0 east, 90 north).
- `goto` returns when the robot has stopped. `pose` has the measured `x`, `y`, `yaw_deg` and how far off they are
  (`error_mm`, `yaw_error_deg`). These can be missing if `reached` is false.
- `robot.check([(x, y, yaw_deg), ...])` returns a list of problems without moving the robot, empty if the points and
  the straight lines between them fit the room. The way to the first point is checked when the robot goes.
- `robot.stopped()` is true if someone pressed stop while the robot was not moving. If you make several recordings
  at one point, check it before each one.
- After such a stop the next `goto` is refused once, even in a new run. Run the script again to go on.
- `goto` raises `Refused` if the move was not accepted and `Aborted` if it failed or was stopped, the message says why.
- Ctrl-C ends the script and stops the robot. Killing the script does not stop the robot.

`examples/measure_grid.py` checks a grid, then moves and records point by point.

From other languages, `POST /goto` with `{"x": 1, "y": 0.5, "yaw_deg": 90}`. It answers when the robot has stopped, so use
a long timeout. Check `reached`, `aborted` is true if the move failed or was stopped.<br>
A refused move answers with an error code and `problems`. If your script ends during a move, send `POST /stop`.<br>
`POST /check` takes one point or `{"points": [...]}`. `GET /status` and `GET /room` only read.

### Staff

On the robot (needs a yaw calibration from the same day):<br>
`python3 gatekeeper.py --room room.json --allow 10.0.0.5` (address of the researcher's computer).

- Only allowed computers can move the robot, anyone on the network can stop it (`emergencystop.py`).
- Allow one computer and one script at a time, and close the GUI.
- Press stop before you take the robot by hand between two moves, so the next `goto` is refused.
- Restart it after a `git pull` or a change of `room.json`.
- Moves and logs are in `~/aurora3_sessions`. `version` in each move is the commit of the robot's code
  (`-dirty` if edited since, `unknown` without git).
- Ctrl-C stops the robot and the gatekeeper, `kill -9` does not stop the robot.

## Run preparations and conventions

- Vicon PC: on eduroam with `10.78.113.197`, Tracker in Live mode with `Dingo` tracked, then
  `vicon/run_vicon_bridge.bat`.<br>
  The bridge loads `/home/aurora3var/vicon_receiver_ws/fastdds_vicon_pc.xml` in WSL. If the address changes,
  change it there and on the robot.
- Robot: `~/.bashrc` sets `ROS_STATIC_PEERS="10.78.113.197"` (Polaris) after the Clearpath line.
- Room frame: origin at the centre, `x` east (4.91 m), `y` north along the long side (7.97 m),
  yaw counter-clockwise from `x`.

## Structure

```
room_gui.py (computer) --ssh, clicked points--> vicon_goto.py (robot)
aurora3_client.py (computer) --http--> gatekeeper.py --starts, one point--> vicon_goto.py (robot)
emergencystop.py (computer) --http, stop--> gatekeeper.py, then zeros --> robot
room.json, room_demo.json: room limits, keep-out boxes, home, dashed line

demo/grid.py -----+
vicon_goto.py ----+--> motion_node.py ----+--> motion_commands.py  Wait, Turn, MoveTo,
run_session.py ---+    in: vicon, odom,   |                        MeasurePose, PD TrackingCorrection
                       joystick (L1, R1)  |
vicon_yaw_calibration.py -----------------+--> nav_utils.py        angle maths, yaw-offset file,
                                                                   PoseFusion, TwistSender (accel limit),
                                                                   lock (one program moves),
                                                                   shutdown helpers
```

`motion_node.py` holds `MotionNode` and `run_motion()`. The node follows the odometry (smooth pose and speed) and `PoseFusion` in
`nav_utils.py` pulls it towards the Vicon pose (with the yaw offset). It aborts if the odometry is stale (0.5 s) or no Vicon sample was accepted for 3 s.
It aborts a move when L1 or R1 is held on the joystick (`--joy-topic`, `--joy-cmd-topic`).
`move_to` lets its plan wait while the robot is behind (from 0.06 m, fully at 0.12 m: carpet is slower on some headings).
It aborts if the robot is more than 0.2 m from the plan or gains less than 2 cm along the line in 2 s, and retries a point not reached 5 s after the plan ends.
After a `turn` the robot moves back onto its point if the turn moved it beyond the arrival tolerance.
`demo/grid.py` contains the grid planner (`build_grid_plan`).

To add a new motion, add a `Command` subclass in `motion_commands.py` with a `step(node, now)` method
and queue it in a plan builder (`build_grid_plan()`, `build_goto_plan()`, `build_session_plan()`).
