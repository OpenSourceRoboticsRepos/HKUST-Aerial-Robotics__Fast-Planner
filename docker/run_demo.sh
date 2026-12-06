#!/bin/bash
# Headless RA-L 2019 kino_replan benchmark: for each kinodynamic-search resolution and map seed,
# launch the CPU (pcl_render) simulator + kino_replan planner, send the goal (-19,0,1) -> (19,0,1),
# monitor the flight, then summarise flight stats, control cost and planner timings.
#   RES="0.1" SEEDS="1 2 3 4 5" TIMEOUT=60 CTRL_MASS=0.98 TAKEOFF_Z=1.0 /opt/demo/run_demo.sh
# RES="0.04 0.1 0.2 1.0" sweeps search/resolution_astar like the paper's Table I.
# GROUND=0 (no floor in the sensed world) CTRL_MASS=0.74 TAKEOFF_Z=0 reproduces the upstream simulator behaviour.
source /opt/ros/melodic/setup.bash
source /catkin_ws/devel/setup.bash
PORT=$((11300 + ${ROS_DOMAIN_ID:-258}))
export ROS_MASTER_URI=http://localhost:$PORT
RES=${RES:-"0.1"}
SEEDS=${SEEDS:-"1 2 3 4 5"}
TIMEOUT=${TIMEOUT:-60}
GROUND=${GROUND:-1}   # 1: ground plane visible to the depth sensor (replication fix); 0: upstream world
echo "[demo] RES=\"$RES\" SEEDS=\"$SEEDS\" GROUND=$GROUND CTRL_MASS=${CTRL_MASS:-0.98} TAKEOFF_Z=${TAKEOFF_Z:-1.0}"
OUT=${OUT:-/tmp/fp_demo}
mkdir -p "$OUT"; rm -f "$OUT"/*.log "$OUT"/*.csv

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

for res in $RES; do
  for seed in $SEEDS; do
    tag="kino_res${res}_seed${seed}"
    echo "[demo] ---- trial $tag ----"
    FP_GROUND=$GROUND FP_MAP_SEED=$seed roslaunch --wait /opt/demo/launch/bench.launch res_astar:=$res ctrl_mass:=${CTRL_MASS:-0.98} > "$OUT/$tag.launch.log" 2>&1 &
    LP=$!
    python /opt/demo/monitor.py _label:=$tag _timeout:=$TIMEOUT _traj_csv:=$OUT/$tag.traj.csv _takeoff_z:=${TAKEOFF_Z:-1.0} 2>&1 | tee "$OUT/$tag.monitor.log" | grep '^\[trial\]'
    kill -INT $LP; wait $LP 2>/dev/null
    sleep 2
  done
done
kill -INT $CORE; wait $CORE 2>/dev/null
python /opt/demo/summarize.py "$OUT"
