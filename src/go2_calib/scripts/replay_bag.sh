#!/bin/bash
# Replays a bag through go2_calib on this laptop, away from the robot network.
# Usage: replay_bag.sh <bag folder> [seconds, default 90]

BAG=${1:?Usage: replay_bag.sh <bag folder> [seconds]}
SECONDS_TO_RUN=${2:-90}
WS=$(cd "$(dirname "$0")/../../.." && pwd)
RESULTS="$WS/bag_results"
LOG="$RESULTS/calibration.log"

source /opt/ros/kilted/setup.bash
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

rm -rf "$RESULTS" && mkdir -p "$RESULTS"
echo "Replaying $BAG for $SECONDS_TO_RUN s. Live log: $LOG"

ros2 launch go2_calib calibrate.launch.py use_sim_time:=true use_previous:=false \
  result_dir:="$RESULTS" camera_tf_child:=camera_depth_optical_frame > "$LOG" 2>&1 &
LAUNCH_PID=$!
sleep 4

timeout "$SECONDS_TO_RUN" ros2 bag play "$BAG" --clock --loop \
  --exclude-topics /camera/extrinsics/depth_to_color > /dev/null 2>&1

kill -INT "$LAUNCH_PID" 2>/dev/null
wait "$LAUNCH_PID" 2>/dev/null

echo
echo "Last update per link:"
for node in imu_calib floor_calib l1_calib depth_calib; do
  line=$(grep -a "\[$node\]" "$LOG" | grep -aE "offset|link|Link" | tail -1 | sed -E 's/^.*\]: //')
  echo "  $node: ${line:-no result}"
done
echo
echo "Result files in $RESULTS:"
ls "$RESULTS"/*.yaml 2>/dev/null || echo "  none"
