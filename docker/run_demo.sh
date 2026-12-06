#!/bin/bash
# Headless Fast-Planner benchmark: for each map seed and planner, launch the CPU
# (pcl_render) simulator + planner, send the goal (-19,0,1) -> (19,0,1), monitor
# the flight, then summarise flight stats and planner timings.
#   PLANNERS="topo kino" SEEDS="1 2 3" TIMEOUT=60 CTRL_MASS=0.98 TAKEOFF_Z=1.0 /opt/demo/run_demo.sh
# CTRL_MASS=0.74 TAKEOFF_Z=0 reproduces the upstream simulator behaviour (controller mass mismatch,
# drone resting on the ground when the goal is sent).
source /opt/ros/melodic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11518}
PORT=${ROS_MASTER_URI##*:}
PLANNERS=${PLANNERS:-"topo kino"}
SEEDS=${SEEDS:-"1 2 3"}
TIMEOUT=${TIMEOUT:-60}
OUT=${OUT:-/tmp/fp_demo}
mkdir -p "$OUT"; rm -f "$OUT"/*.log

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

for seed in $SEEDS; do
  for pl in $PLANNERS; do
    tag="${pl}_seed${seed}"
    echo "[demo] ---- trial $tag ----"
    FP_MAP_SEED=$seed roslaunch --wait /opt/demo/launch/bench.launch planner:=$pl ctrl_mass:=${CTRL_MASS:-0.98} > "$OUT/$tag.launch.log" 2>&1 &
    LP=$!
    python /opt/demo/monitor.py _label:=$tag _timeout:=$TIMEOUT _traj_csv:=$OUT/$tag.traj.csv _takeoff_z:=${TAKEOFF_Z:-1.0} 2>&1 | tee "$OUT/$tag.monitor.log" | grep '^\[trial\]'
    kill -INT $LP; wait $LP 2>/dev/null
    sleep 2
  done
done
kill -INT $CORE; wait $CORE 2>/dev/null
python /opt/demo/summarize.py "$OUT"
