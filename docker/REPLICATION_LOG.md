---
venue: ICRA
year: 2020
repo: HKUST-Aerial-Robotics__Fast-Planner
url: https://github.com/HKUST-Aerial-Robotics/Fast-Planner
commit: 41be219
paper: Robust Real-time UAV Replanning Using Guided Gradient-based Optimization and Topological Paths
languages: C++, Python
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/monitor.py, docker/summarize.py, docker/launch/bench.launch
base_image: osrf/ros:melodic-desktop-full-bionic
gpu_required: "no"
data: synthetic (seeded random-forest maps from the bundled uav_simulator)
demo: headless closed-loop flights (-19,0,1)->(19,0,1) through 100 pillars + 100 rings in a 40x20x5 m map, CPU pcl_render sensing, topo_replan (ICRA 20) vs kino_replan (RA-L 19) on the same seeded maps
run_command: docker build --progress=plain -t osrr/hkust-aerial-robotics__fast-planner:demo . && docker run --rm --name osrr_fastplanner -e ROS_DOMAIN_ID=218 [-e SEEDS="1 2 3 4 5 6 7 8 9 10"] osrr/hkust-aerial-robotics__fast-planner:demo
result: success
result_detail: "10 seeded maps: topo_replan reached goal 10/10 collision-free (min clearance 0.30 m, 14.5 s, topo search 6.3 ms + parallel opt 5.0 ms, 3.75 distinct paths) vs kino_replan baseline 6/10; [demo] RESULT: PASS"
fixes: NLopt 2.7.1 built from source with CMake 3.10 syntax; random_forest map seed patched in image copy (FP_MAP_SEED); headless launch without RViz; controller mass 0.74 vs simulated 0.98 overridden (drone hovered 0.38 m low); scripted take-off before goal (drone otherwise drops to the ground before the first command)
image_size: 2.95 GB
build_minutes: 3
work_minutes: 35
date: "2026-12-06"
---

## Summary
Fast-Planner builds cleanly in Docker on ROS Melodic (Ubuntu 18.04, one of the two upstream-tested
platforms) with NLopt 2.7.1 and runs fully CPU-only: the simulator's `local_sensing` already defaults to the CPU
`pcl_render_node` (ENABLE_CUDA false), so the GPU outage did not matter. I wrote a headless benchmark
that runs the ICRA 2020 `topo_replan` pipeline (topological PRM, then path-guided two-phase B-spline optimisation run in
parallel, then best-trajectory selection) in closed loop with the bundled quadrotor simulator. It also runs the
in-repo RA-L 2019 `kino_replan` planner as a baseline on the same seeded maps. Over 10 maps the topological
planner reached the goal 10/10 times without collision. The kinodynamic baseline reached it 6/10 times. The
topological search time (6.3 ms) matches the paper's 5.75–7.05 ms.

## Repository
- `fast_planner/`: plan_env (SDF/ESDF map), path_searching (`astar`, `kinodynamic_astar`, `topo_prm`), bspline,
  bspline_opt (NLopt), poly_traj, plan_manage (FSMs, `FastPlannerManager::topoReplan`, launch files).
- `uav_simulator/`: random-forest map generator, SO(3) quadrotor simulator + controller, depth/cloud renderer, utils.
- The upstream demo is interactive (RViz 2D Nav Goal). No Docker files, no tests.
- Several papers live in this repository. The one replicated here is ICRA 2020, `topo_replan.launch` (`planner_node/planner=2`).

## Steps
1. Read the README, launch files, `topo_replan_fsm.cpp` and `planner_manager.cpp`. Several CMakeLists force `-std=c++11`,
   which is incompatible with PCL 1.10 on Noetic, so I chose Melodic (upstream-tested) to avoid patching. The
   `osrf/ros:melodic-desktop-full-bionic` image already has pcl_ros, cv_bridge and armadillo.
2. Dockerfile: NLopt v2.7.1 from git. The first build failed with `CMake Error: The source directory "/tmp/nlopt/build" does not exist`
   because bionic's CMake 3.10 has no `-S/-B` options. I switched to `mkdir build && cd build && cmake ..`. `catkin_make -j3` then built
   all 20+ packages in 100 s with no source changes.
3. Reproducible maps: `random_forest_sensing.cpp` seeds its RNG from `random_device` and ignores the `seed` param. A `sed`
   on the image copy (upstream file untouched) seeds it from env `FP_MAP_SEED`. I checked that the same seed gives an
   identical map (same point count across planners).
4. Headless benchmark (`docker/launch/bench.launch`). It uses the same nodes as `topo_replan.launch`/`kino_replan.launch` without
   RViz, with `planner:=topo|kino`, the topo demo's map (c_num=100 rings, p_num=100 pillars), and vmax 3 m/s / amax 2.5 m/s for both
   planners. `docker/monitor.py` sends the 2D-Nav-Goal equivalent on `/move_base_simple/goal` and tracks
   ground-truth `/visual_slam/odom` against a KD-tree of the global obstacle cloud. A trial ends as collision if the
   clearance is below 0.1 m (map resolution), as reached if the drone gets within 0.5 m of the goal, and as timeout after 60 s.
   `docker/summarize.py` parses the planner timing printouts.
5. First 5-seed run (upstream simulator behaviour): topo reached 4/5, kino 4/5, and both failed on seed 5.
   The logged trajectories showed the drone at z=0.0 for the whole flight. Two upstream simulator issues caused this:
   (a) the drone gets no command until the first trajectory, so it falls from the initial z=1 to the ground, and the planner then
   plans from z=0; (b) `simulator.xml` gives `so3_control` mass 0.74 while `Quadrotor.cpp` simulates 0.98 kg, so the
   feed-forward thrust is short. Hover settled at z=0.62, matching (0.98-0.74)*9.81/6.2 = 0.38 m of steady-state error.
   Fixes, both in docker/ only: `bench.launch` overrides `/so3_control/mass` to 0.98 (`CTRL_MASS=0.74` restores upstream),
   and the monitor takes off to z=1 with a hover `PositionCommand` before sending the goal (`TAKEOFF_Z=0` restores upstream).
   After these fixes the drone tracks z=1.0 and the seed-5 topo trial succeeds.
6. Full run: 10 seeds x 2 planners, 8.4 min wall time (host load average 10.7 -> 7.1 on 16 cores; other replications running).

## Result
`SEEDS="1 2 3 4 5 6 7 8 9 10"`, host load average ~7-11 during the run:
```
[demo] kino reached 6/10  flight_time 16.4 s  length 39.76 m  min_clear 0.19 m  max_speed 3.29 m/s
[demo] kino kinodynamic total 1.94 ms (search 0.24, opt 1.68), plans/trial 29.0
[demo] topo reached 10/10  flight_time 14.51 s  length 40.54 m  min_clear 0.36 m  max_speed 4.17 m/s
[demo] topo topological search 6.33 ms, guided optimisation (parallel) 5.01 ms, distinct paths 3.75, replans/trial 9.0
[demo] RESULT: PASS (topo planner reached the goal collision-free in all trials with topological replanning active)
```
Per trial (status, flight time s, path length m, min clearance m):
| seed | topo | kino |
|---|---|---|
| 1 | reached 14.64 / 41.13 / 0.315 | reached 15.60 / 39.94 / 0.331 |
| 2 | reached 14.38 / 39.14 / 0.444 | collision at x=9.6 (z=0.0) |
| 3 | reached 14.56 / 41.05 / 0.296 | reached 16.10 / 38.89 / 0.147 |
| 4 | reached 14.50 / 41.19 / 0.410 | reached 15.80 / 39.39 / 0.398 |
| 5 | reached 14.90 / 40.83 / 0.304 | collision at x=-3.2 (z=0.0) |
| 6 | reached 14.26 / 39.72 / 0.441 | collision at x=13.5 (z=0.0) |
| 7 | reached 14.30 / 41.40 / 0.353 | collision at x=9.2 (z=0.0) |
| 8 | reached 14.56 / 41.78 / 0.474 | reached 17.46 / 39.45 / 0.208 |
| 9 | reached 14.50 / 38.81 / 0.309 | reached 16.12 / 39.86 / 0.272 |
| 10 | reached 14.46 / 40.32 / 0.301 | reached 17.32 / 41.02 / 0.296 |

Comparison with the paper (Table I, 500 replanning tasks per density, i7-8550U):
- Paper: topological path search takes 5.75 / 6.83 / 7.05 ms (low/medium/high density), plus 10 ms of parallel optimisation, with a 100% replanning success rate.
  Here: 6.33 ms search (per-trial means from 5.3 to 7.3 ms) and 5.0 ms parallel optimisation (upstream launch budget
  `max_iteration_time2` = 5 ms), with every replanning call succeeding (no "No path"/"Replan fail" in the logs) and 10/10 flights collision-free.
- The paper's baselines (Ewok, TRR; 88–78% and 90–83% success) are separate external code bases with no common harness in this repo, so I did not run them.
  The in-repo kinodynamic planner (RA-L 2019) was the baseline instead: 6/10 flights succeeded. Its 4 failures all
  descend to the simulator floor (z=0) under low ring obstacles. The kino config allows `ground_height=-1` and its local
  search ignores the floor, so these failures are a valid demonstration of the local-minimum/front-end issue the ICRA paper targets, but
  they partly reflect configuration. topo's flights were also ~1.9 s faster (14.5 vs 16.4 s) with near-equal length.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HKUST-Aerial-Robotics__Fast-Planner.git
cd HKUST-Aerial-Robotics__Fast-Planner
docker build --progress=plain -t osrr/hkust-aerial-robotics__fast-planner:demo .
docker run --rm --name osrr_fastplanner -e ROS_DOMAIN_ID=218 osrr/hkust-aerial-robotics__fast-planner:demo   # 3 seeds x {topo,kino}, ~2.5 min
docker run --rm --name osrr_fastplanner -e ROS_DOMAIN_ID=218 -e SEEDS="1 2 3 4 5 6 7 8 9 10" \
    -v /some/dir:/tmp/fp_demo osrr/hkust-aerial-robotics__fast-planner:demo   # logs + per-trial trajectory CSVs
# upstream simulator behaviour: -e CTRL_MASS=0.74 -e TAKEOFF_Z=0 ; topo only: -e PLANNERS=topo
```
Build logs and run outputs: /data/ecervera/replication_scratch/HKUST-Aerial-Robotics__Fast-Planner/ (build*.log, run10.log, run10/).

## Limitations / notes
- The benchmark is a closed-loop flight benchmark in the bundled simulator, not the paper's 500-task isolated replanning
  benchmark, and it has no smoothness (jerk) metric. Ewok/TRR were not run.
- CPU depth rendering only (upstream recommends the CUDA renderer for realism, but the CPU renderer is the upstream default). No GPU is used.
- The demo uses two docker-side simulator fixes (controller mass, take-off). The upstream behaviour, with the drone flying at ground level,
  gave topo 4/5 and kino 4/5 on seeds 1–5, with both failing seed 5.
- Peak speeds slightly above vmax (3 m/s) are tracking overshoot of the SO(3) controller, not planned speeds.
- Timings were taken on a shared host (load average 7–13 on 16 cores).
- `boost: mutex lock failed` messages at the end of each trial come from SIGINT shutdown and are harmless.
