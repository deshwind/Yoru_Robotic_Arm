#!/bin/bash
# Start Yoru Arm (simulation in light mode + web UI) and open it in the Windows browser.
# Used by the "Yoru Arm" desktop shortcut; closing that window stops everything.
#   yoru_start.sh            light mode (no Gazebo window, no RViz)
#   yoru_start.sh --full     with the Gazebo window and RViz
STATE=~/.local/state/yoru_arm
mkdir -p "$STATE"
open_browser() { [ -n "$YORU_NO_BROWSER" ] && return; cmd.exe /c start "" "http://localhost:8080" >/dev/null 2>&1 || xdg-open http://localhost:8080 >/dev/null 2>&1; }

if curl -s -o /dev/null --max-time 2 localhost:8080/api/state; then
  echo "Yoru Arm is already running - opening it."
  open_browser
  exit 0
fi

source /opt/ros/humble/setup.bash
source ~/robotic_arm/install/setup.bash
ARGS="light:=true"
[ "$1" = "--full" ] && ARGS=""
echo "Starting Yoru Arm ($([ -n "$ARGS" ] && echo light mode || echo full mode))..."
setsid ros2 launch arm_bringup gazebo.launch.py $ARGS > "$STATE/sim.log" 2>&1 &
PID=$!
cleanup() { echo; echo "Stopping Yoru Arm..."; ~/robotic_arm/scripts/yoru_stop.sh >/dev/null; }
trap cleanup EXIT INT TERM HUP

for i in $(seq 1 120); do
  if curl -s --max-time 1 localhost:8080/api/state 2>/dev/null | grep -q '"connected": true'; then
    echo "Ready. Opening http://localhost:8080"
    echo "Keep this window open while you use Yoru Arm; close it (or press Ctrl+C) to stop."
    open_browser
    break
  fi
  if ! kill -0 $PID 2>/dev/null; then echo "Yoru Arm stopped while starting; see $STATE/sim.log"; exit 1; fi
  sleep 1
done
wait $PID
