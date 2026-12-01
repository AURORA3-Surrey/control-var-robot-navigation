#!/bin/bash
# LOOP FOR VAR DEMO
# do chmod +x demo/grid_loop.sh once and run it from anywhere with ./demo/grid_loop.sh
# 3x3 grid on the 3.0 x 0.8 m tape rectangle (start on the corner with the least room x and y, 3 m along room x)
# to change topic --vicon-topic /vicon/Other/Name
# change pause length with LOOP_SLEEP_SECS=10 ./demo/grid_loop.sh
# for faster laps do ./demo/grid_loop.sh --max-speed >0.15
# ctrl-C stops the whole loop

set -u

SLEEP_SECS="${LOOP_SLEEP_SECS:-5}"
NODE_PID=""

set +u
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}" || { echo "ROS 2 jazzy setup.bash not found"; exit 1; }
set -u
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export ROS_STATIC_PEERS="${ROS_STATIC_PEERS:-10.78.113.197}"

cd "$(dirname "$0")/.." || exit 1
for f in demo/grid.py motion_node.py motion_commands.py nav_utils.py; do
    [ -f "$f" ] || { echo "$f not found in the repository root"; exit 1; }
done

run_count=0

# ctrl-c kill handling
cleanup() {
    trap '' INT TERM HUP
    pid="${NODE_PID}"
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
        echo
        echo "loop: stopping grid node (pid ${pid}) - zero-twist burst incoming..."
        kill -INT "$pid" 2>/dev/null
        tries=0
        while kill -0 "$pid" 2>/dev/null && [ "$tries" -lt 10 ]; do
            sleep 0.5; tries=$((tries + 1))
        done
        if kill -0 "$pid" 2>/dev/null; then
            kill -TERM "$pid" 2>/dev/null
            tries=0
            while kill -0 "$pid" 2>/dev/null && [ "$tries" -lt 6 ]; do
                sleep 0.5; tries=$((tries + 1))
            done
        fi
        if kill -0 "$pid" 2>/dev/null; then
            echo "loop: node did not exit - killing it hard"
            kill -KILL "$pid" 2>/dev/null
        fi
        wait "$pid" 2>/dev/null
    fi
    # force the robot to zero velocity from the shell
    if [ "${FINAL_STOP_PUB:-1}" = "1" ] && command -v ros2 >/dev/null 2>&1; then
        echo "loop: publishing 4x zero /do150_0092/cmd_vel from the shell as final stop..."
        timeout 10 ros2 topic pub --times 4 --rate 2 /do150_0092/cmd_vel \
            geometry_msgs/msg/TwistStamped \
            '{header: auto, twist: {linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}}' \
            >/dev/null 2>&1 || true
    fi
    echo "loop: stopped after ${run_count} run(s)"
    exit 0
}
trap cleanup INT TERM HUP

while true; do
    run_count=$((run_count + 1))
    echo "=================================================================="
    echo " GRID LOOP - run #${run_count}   (ctrl-C quits | else joystick or Motion Stop)"
    echo "=================================================================="
    # DEMO taped rectangle: 3 rows x 3 cols, 1.5 m along room x, 0.4 m along room y
    python3 -m demo.grid --grid-size 3 --grid-cols 3 --cell-size-x 1.5 --cell-size-y 0.4 --max-speed 0.15 --turn-speed 0.2 --min-speed 0.01 0.07 --room room.json "$@" &
    NODE_PID=$!
    wait "$NODE_PID"
    status=$?
    NODE_PID=""
    if [ "$status" -eq 130 ] || [ "$status" -eq 143 ]; then
        echo "loop: run #${run_count} was interrupted (status ${status})"
        break
    fi
    if [ "$status" -ne 0 ]; then
        break
    fi
    echo " run #${run_count} done - next run in ${SLEEP_SECS} s (Ctrl-C quits)"
    sleep "${SLEEP_SECS}"
done

echo "last run exited with status ${status:-?}, put the robot back on a tape corner"
echo "(facing along the 3 m side, tape to its right), then ./demo/grid_loop.sh."
