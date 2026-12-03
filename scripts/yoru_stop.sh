#!/bin/bash
# Stop a running Yoru Arm simulation (everything the launch started).
# SIGTERM, not SIGINT: programs started in the background from a script ignore SIGINT.
pids=$(pgrep -f "ros2 launch arm_bringup gazebo.launch.py" | grep -vx -e "$$" -e "$PPID")
[ -z "$pids" ] && ! pgrep -x gzserver >/dev/null && { echo "Yoru Arm isn't running."; exit 0; }
kill -TERM $pids 2>/dev/null
for i in $(seq 1 20); do pgrep -x gzserver >/dev/null || pgrep -f "arm_control/lib/arm_control/" >/dev/null || break; sleep 0.5; done
# anything still hanging on
left=$(pgrep -f "ros2 launch arm_bringup gazebo.launch.py|arm_control/lib/arm_control/|robot_state_publisher --ros-args|controller_manager/spawner")
left=$(echo "$left" | grep -vx -e "$$" -e "$PPID")
[ -n "$left" ] && kill -9 $left 2>/dev/null
pkill -9 -x gzserver 2>/dev/null
echo "Yoru Arm stopped."
