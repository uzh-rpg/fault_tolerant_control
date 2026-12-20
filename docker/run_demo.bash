#!/bin/bash
# Start the headless RotorS + ftc_ctrl simulation, run the flight script,
# then shut everything down. Exit status 0 on PASS.
set -e
source /opt/ros/melodic/setup.bash
source "${WS:-/catkin_ws}/devel/setup.bash"
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
export ROS_HOME="${ROS_HOME:-$(mktemp -d)}"
LOG_DIR="$(mktemp -d)"

roslaunch "$(dirname "$0")/ftc_sim_headless.launch" > "$LOG_DIR/sim.log" 2>&1 &
SIM_PID=$!
cleanup() {
  kill -INT "$SIM_PID" 2>/dev/null || true
  wait "$SIM_PID" 2>/dev/null || true
}
trap cleanup EXIT

# The flight script must start with simulated time: wait (max 120 s) until
# roslaunch has set /use_sim_time on the parameter server.
for _ in $(seq 1 240); do
  if [ "$(rosparam get /use_sim_time 2>/dev/null)" = "true" ]; then break; fi
  sleep 0.5
done

status=0
python "$(dirname "$0")/ftc_demo.py" || status=$?
echo "[demo] simulator log excerpt (ftc_ctrl / rotors_interface):"
grep -E "Initializing|initialized|Parameters loaded|ERROR|FATAL" "$LOG_DIR/sim.log" | head -20 || true
exit $status
