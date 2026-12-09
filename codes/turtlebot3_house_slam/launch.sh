#!/usr/bin/env bash
# Map the TurtleBot3 house with SLAM Toolbox, driven by frontier exploration. No ground truth.
#
#   ./launch.sh [run-name] [--gui] [--no-rviz]
#
#   run-name   folder under runs/ (default: map_<date>_<time>); must not exist yet
#   --gui      show the Gazebo window (default: Gazebo runs headless; RViz still shows the map)
#   --no-rviz  no RViz window
#
# What happens (the same recipe as runs/live_142803, which made maps/turtlebot3_house.*):
#   1. Gazebo (house world, front door closed), TurtleBot3 Burger at the spawn point, ROS bridge,
#      gyro odometry, scan filter and SLAM Toolbox: launch/slam_house.launch.py
#   2. tools/explore/explore.py drives to the nearest unexplored frontier until none is left, then
#      back to the start. It sees ONLY /map, /scan and the SLAM pose; it runs in a sandbox where no
#      file of the house (world, models) is visible, and no ground-truth topic exists.
#   3. Every minute a checkpoint map is saved; at the end the final map (0.05 m), SLAM Toolbox's
#      pose graph, and a 0.2 m copy (tools/export_grid.py) for the path planners.
#
# Safety (this laptop's NVIDIA GPU has fallen off the bus during Gazebo runs):
#   Gazebo and RViz run in software rendering (tools/nogpu.sh); the run stops if Gazebo has
#   opened the GPU anyway, and stops at once if the kernel logs an NVIDIA error.
#
# Output, in runs/<run-name>/:
#   map_005.pgm/.yaml   the map, 0.05 m cells        map_020.pgm/.yaml   the same map, 0.2 m cells
#   posegraph.*         SLAM Toolbox pose graph       checkpoint.*        latest map during the run
#   explore.log         the explorer's frontiers      bag/                /scan, /odom, /tf, ... recorded
#   sim.log, bag.log, save.log, roslog/
# The run never touches maps/. To use a new map there, copy it yourself (the script prints how).
P=$(dirname "$(realpath "$0")")
NAME="" GUI=false RVIZ=true
for arg in "$@"; do
  case $arg in
    --gui) GUI=true ;;
    --no-rviz) RVIZ=false ;;
    -h|--help) sed -n '2,27p' "$0"; exit 0 ;;
    -*) echo "unknown option $arg"; exit 2 ;;
    *) NAME=$arg ;;
  esac
done
R=$P/runs/${NAME:-map_$(date +%Y%m%d_%H%M%S)}
mkdir "$R" || { echo "$R already exists: choose another run name"; exit 1; }
echo "run folder: $R"

source /opt/ros/humble/setup.bash
unset GTK_PATH SNAP_COMMON                    # VS Code's snap: crashes RViz / moves slam_toolbox files
export PYTHONDONTWRITEBYTECODE=1 GZ_PARTITION=house_slam ROS_LOG_DIR=$R/roslog
since=$(date '+%Y-%m-%d %H:%M:%S')

# The explorer publishes on its own topic, house_sim/cmd_vel; the bridge passes it to the robot.
sed 's#ros_topic_name: "cmd_vel"#ros_topic_name: "house_sim/cmd_vel"#' "$P/config/bridge.yaml" > "$R/bridge.yaml"

groups=()
start() { local log=$1; shift; setsid "$@" > "$R/$log" 2>&1 < /dev/null & groups+=($!); }
cleanup() {
  echo "stopping..."
  for g in "${groups[@]}"; do kill -INT -- -"$g" 2>/dev/null; done
  sleep 8
  for g in "${groups[@]}"; do kill -KILL -- -"$g" 2>/dev/null; done
  echo STOPPED
}
trap cleanup EXIT
trap 'exit 130' INT TERM
nvidia_error() { journalctl -k --no-pager --since "$since" 2>/dev/null | grep -qE 'NVRM: Xid|fallen off the bus'; }
save_map() {   # save_map <prefix>: /map from SLAM Toolbox, same thresholds as maps/turtlebot3_house.yaml
  timeout 40 ros2 run nav2_map_server map_saver_cli -f "$1" --free 0.196 --ros-args -p save_map_timeout:=20.0 \
    >> "$R/save.log" 2>&1
}

# 1. Simulation + SLAM
start sim.log ros2 launch "$P/launch/slam_house.launch.py" gui:=$GUI rviz:=$RVIZ bridge:="$R/bridge.yaml"
start bag.log ros2 bag record -o "$R/bag" --max-cache-size 0 /clock /scan /imu /wheel_odom /odom /tf /tf_static
echo "starting Gazebo and SLAM Toolbox (about 15 s)..."
sleep 15
gz_pids=$(pgrep -u "$USER" -f '^gz sim')
[ -n "$gz_pids" ] || { echo "ABORT: Gazebo is not running, see $R/sim.log"; exit 1; }
for p in $gz_pids; do
  if ls -l /proc/$p/fd 2>/dev/null | grep -qE '/dev/(nvidia|dri)' || grep -qE 'nvidia' /proc/$p/maps 2>/dev/null; then
    echo "ABORT: Gazebo opened the GPU"; exit 1
  fi
done
echo "Gazebo is running in software rendering (GPU not used)"

# 2. Exploration, in a sandbox: /home and /tmp are empty there except the explorer itself
setsid bwrap --dev-bind / / --tmpfs /home --tmpfs /tmp --ro-bind "$P/tools/explore" /tmp/explore --chdir /tmp \
  sh -c 'echo "house files visible to the explorer: $(find /home /tmp -iname "*.sdf" -o -iname "*house*" 2>/dev/null | wc -l)";
         export ROS_LOG_DIR=/tmp/explore_log; exec timeout 2100 /usr/bin/python3 /tmp/explore/explore.py' \
  > "$R/explore.log" 2>&1 < /dev/null &
explorer=$!
groups+=("$explorer")
echo "exploring (up to 35 min); follow it with:  tail -f $R/explore.log"
n=0
while kill -0 "$explorer" 2>/dev/null; do
  sleep 10; n=$((n + 1))
  if nvidia_error; then echo "ABORT: NVIDIA error in the kernel log"; exit 1; fi
  if [ $((n % 6)) -eq 0 ]; then save_map "$R/checkpoint"; fi
done
wait "$explorer"; echo "explorer finished (rc=$?): $(tail -n 1 "$R/explore.log")"

# 3. Save the results
sleep 3
save_map "$R/map_005"; echo "map save rc=$?"
timeout 30 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$R/posegraph'}" >> "$R/save.log" 2>&1; echo "pose graph rc=$?"
if [ -f "$R/map_005.yaml" ]; then
  /usr/bin/python3 "$P/tools/export_grid.py" "$R/map_005" "$R/map_020" 0.2 && echo "0.2 m map: $R/map_020.pgm"
fi
sync
cat <<EOF

FINISHED. Results in $R
To use this map for the planners and Nav2 (replaces the current maps/turtlebot3_house*):
  cp $R/map_005.pgm $P/maps/turtlebot3_house.pgm
  cp $R/map_020.pgm $P/maps/turtlebot3_house_020.pgm
(the .yaml files in maps/ already point to these image names; check the origin matches: $(grep origin "$R/map_005.yaml" 2>/dev/null))
EOF
