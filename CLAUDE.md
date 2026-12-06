# CLAUDE.md

## What this is
Fast-Planner (HKUST Aerial Robotics): ROS 1 catkin workspace content for quadrotor local replanning in unknown
environments. It hosts the code of several papers:
- RA-L 2019 "Robust and Efficient Quadrotor Trajectory Generation for Fast Autonomous Flight" -> `kino_replan`
  (kinodynamic A* front end + B-spline gradient optimisation).
- ICRA 2020 "Robust Real-time UAV Replanning Using Guided Gradient-based Optimization and Topological Paths" ->
  `topo_replan` (topological PRM finds several topologically distinct paths around the colliding part of a global
  min-snap reference; each path guides a two-phase B-spline optimisation, run in parallel threads; best is selected).
- A lightweight `uav_simulator` (random forest map, SO(3) quadrotor + controller, depth/point-cloud sensor).

## Build
Dependencies: ROS Melodic (Ubuntu 18.04) or Noetic, NLopt v2.7.1 (from source), libarmadillo-dev.
```
cd ~/catkin_ws/src && ln -s <this repo> . && cd .. && catkin_make
```
`uav_simulator/local_sensing` defaults to the CPU renderer (`ENABLE_CUDA false`); the CUDA depth renderer is optional.
Several CMakeLists force `-std=c++11` (fine on Melodic/PCL 1.8; Noetic/PCL 1.10 needs C++14).

## Run (upstream, with GUI)
`roslaunch plan_manage rviz.launch` and `roslaunch plan_manage topo_replan.launch` (or `kino_replan.launch`),
then click a 2D Nav Goal in RViz.

## Architecture
- `fast_planner/plan_env`: SDFMap (probabilistic occupancy from depth/cloud + ESDF), EDTEnvironment.
- `fast_planner/path_searching`: `astar`, `kinodynamic_astar` (RA-L 19), `topo_prm` (ICRA 20: guard/connector
  sampling, path search, shortcut, equivalence pruning, select K shortest).
- `fast_planner/bspline`, `bspline_opt`: non-uniform B-spline, NLopt-based gradient optimiser (guide/smooth/distance/feasibility costs).
- `fast_planner/poly_traj`: min-snap global reference.
- `fast_planner/plan_manage`: `FastPlannerManager` (`kinodynamicReplan`, `planGlobalTraj`, `topoReplan`,
  `optimizeTopoBspline`, `planYaw`), FSMs `kino_replan_fsm`, `topo_replan_fsm`, `fast_planner_node`
  (`planner_node/planner` 1=kino, 2=topo), `traj_server`; launch files in `launch/`.
- `uav_simulator`: `map_generator/random_forest`, `so3_quadrotor_simulator`, `so3_control`, `local_sensing` (`pcl_render_node`), utils.

## Docker (replication, RA-L 2019 kino_replan)
This copy of the repo is the replication of the RA-L 2019 paper (kinodynamic search + B-spline optimisation +
iterative time adjustment, `kino_replan`, `planner_node/planner=1`). The ICRA 2020 topo_replan replication of the same
commit lives in /data/ecervera/OSRR/ICRA/2020/repos/HKUST-Aerial-Robotics__Fast-Planner.
- `Dockerfile` (root): same build as the ICRA copy (`osrf/ros:melodic-desktop-full-bionic` + NLopt 2.7.1 +
  catkin_make -j3; image copy of `random_forest_sensing.cpp` seeded by env `FP_MAP_SEED`); tag `:ral2019`.
- `docker/launch/bench.launch`: headless `kino_replan.launch` equivalent (no RViz): upstream kino map (150 pillars +
  10 rings in 40x20x5 m), vmax 3, amax 2, start (-19,0,1), goal (19,0,1); `res_astar:=` overrides
  `search/resolution_astar` (primitive pruning grid, the "Res." of the paper's Table I); `ctrl_mass` (default 0.98).
- `docker/monitor.py`: takes off to z=1, sends the goal, tracks ground-truth odometry vs. the global obstacle cloud
  (KD-tree): reached/collision (<0.1 m)/timeout, flight time, path length, min clearance; from `/planning/pos_cmd`:
  int|a|^2 dt, int|jerk|^2 dt (finite-diff of commanded acc), max per-axis commanded vel/acc.
- `docker/summarize.py`: parses `[kino replan]: time: .., search: .., optimize: .., adjust time: ..`, search
  success/retry/fail, reallocation ratios; prints per-resolution summary and `[demo] RESULT: PASS|FAIL`
  (PASS: >= 80% of flights at res 0.1 reach the goal collision-free).
- `docker/patch_ground.sh`: image-build patch of `random_forest_sensing.cpp`: env `FP_GROUND=1` adds a floor layer
  (z=-0.05) to the simulated world. Upstream has no floor, the sensor never sees the ground, and with `ground_height=-1` the
  kino search may route the drone below the simulator floor (z=0) where it gets stuck.
- `docker/run_demo.sh`: default CMD; env `GROUND` (default 1), `RES` (default "0.1"), `SEEDS` (default "1 2 3 4 5"), `TIMEOUT`,
  `CTRL_MASS`, `TAKEOFF_Z`. ROS master port 11300 + ROS_DOMAIN_ID.
```
docker build --progress=plain -t osrr/hkust-aerial-robotics__fast-planner:ral2019 .
docker run --rm --name osrr_fastplanner_ral19 -e ROS_DOMAIN_ID=258 osrr/hkust-aerial-robotics__fast-planner:ral2019
docker run --rm --name osrr_fastplanner_ral19 -e ROS_DOMAIN_ID=258 -e SEEDS="1 2 3 4 5 6 7 8 9 10" \
    -e RES="0.04 0.1 0.2 1.0" osrr/hkust-aerial-robotics__fast-planner:ral2019
```
CPU only; no GPU needed. Docker-side simulator fixes (defaults): `CTRL_MASS=0.98` (upstream so3_control mass 0.74 vs
simulated 0.98 kg) and `TAKEOFF_Z=1.0` (hover command before the goal); `GROUND=1` (floor visible to the sensor). `-e GROUND=0 -e CTRL_MASS=0.74 -e TAKEOFF_Z=0` = upstream.
