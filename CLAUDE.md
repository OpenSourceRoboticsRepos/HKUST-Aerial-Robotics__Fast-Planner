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

## Docker (replication)
- `Dockerfile` (root): `osrf/ros:melodic-desktop-full-bionic` + NLopt 2.7.1 + catkin_make -j3. Image copy of
  `random_forest_sensing.cpp` is patched so the random map is seeded by env `FP_MAP_SEED` (upstream file untouched).
- `docker/launch/bench.launch`: headless launch (no RViz), `planner:=topo|kino`, same map/limits (vmax 3, amax 2.5,
  100 pillars + 100 rings in 40x20x5 m), start (-19,0,1), goal (19,0,1).
- `docker/monitor.py`: sends the goal, tracks ground-truth odometry vs. the global obstacle cloud (KD-tree),
  reports reached/collision/timeout, flight time, path length, min clearance.
- `docker/summarize.py`: parses planner logs (`[Topo]: total time`, `[planner]: optimization time`,
  `[kino replan]: time`) and prints per-planner summary and `[demo] RESULT: PASS|FAIL`.
- `docker/run_demo.sh`: default CMD; env `PLANNERS` (default "topo kino"), `SEEDS` (default "1 2 3"), `TIMEOUT`.
```
docker build --progress=plain -t osrr/hkust-aerial-robotics__fast-planner:demo .
docker run --rm --name osrr_fastplanner -e ROS_DOMAIN_ID=218 osrr/hkust-aerial-robotics__fast-planner:demo
```
ROS master runs on port 11518 inside the container. CPU only; no GPU needed.

Docker-side simulator fixes (defaults): `CTRL_MASS=0.98` (upstream so3_control mass 0.74 vs simulated 0.98 kg makes the
drone hover ~0.38 m low) and `TAKEOFF_Z=1.0` (hover command before the goal; upstream the drone drops to the ground
before the first trajectory). `-e CTRL_MASS=0.74 -e TAKEOFF_Z=0` reproduces upstream behaviour.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__fast-planner:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__fast-planner:demo osrr/hkust-aerial-robotics__fast-planner:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
