---
venue: RAL
year: 2019
repo: HKUST-Aerial-Robotics__Fast-Planner
url: https://github.com/HKUST-Aerial-Robotics/Fast-Planner
commit: 41be219
paper: Robust and Efficient Quadrotor Trajectory Generation for Fast Autonomous Flight
languages: C++, Python
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/monitor.py, docker/summarize.py, docker/patch_ground.sh, docker/launch/bench.launch
base_image: osrf/ros:melodic-desktop-full-bionic
gpu_required: "no"
data: synthetic (seeded random-forest maps from the bundled uav_simulator)
demo: headless closed-loop kino_replan flights (-19,0,1)->(19,0,1) through 150 pillars + 10 rings (40x20x5 m, vmax 3, amax 2), CPU pcl_render sensing, sweep over kinodynamic-search resolution 0.04/0.1/0.2/1.0 m (paper Table I)
run_command: docker build --progress=plain -t osrr/hkust-aerial-robotics__fast-planner:ral2019 . && docker run --rm --name osrr_fastplanner_ral19 -e ROS_DOMAIN_ID=258 [-e SEEDS="1 2 3 4 5 6 7 8 9 10" -e RES="0.04 0.1 0.2 1.0"] osrr/hkust-aerial-robotics__fast-planner:ral2019
result: success
result_detail: "kino_replan res 0.1: 10/10 seeded maps reached collision-free (17.3 s, 41.8 m, planning 1.63 ms = search 0.24 + B-spline opt 1.38 + time adjust 0.01 ms); res sweep 0.04/0.1/0.2/1.0 m: 10/10/10/9 reached, search success 100/100/100/92.9%; upstream world without floor 8/10/10/10; default run 5/5 [demo] RESULT: PASS"
fixes: same image build as the ICRA 2020 replication (NLopt 2.7.1 with CMake 3.10 syntax; random_forest seed via FP_MAP_SEED); headless launch without RViz; controller mass 0.74 vs simulated 0.98 overridden; scripted take-off; optional ground plane in the simulated world (GROUND=1, default) because the planner otherwise routes below the simulator floor
image_size: 2.97 GB
build_minutes: 1
work_minutes: 50
date: "2026-12-06"
---

## Summary
The same Fast-Planner commit was replicated earlier today for the ICRA 2020 topological planner. This replication targets
the RA-L 2019 pipeline: kinodynamic A* path search, then B-spline gradient optimisation on the ESDF, then iterative
time adjustment (`kino_replan`, `planner_node/planner=1`). The image build is identical to the ICRA one, so all layers
came from the cache. It adds one incremental layer (an optional ground-plane patch) and the RA-L demo scripts, under its own tag `:ral2019`.
Everything runs CPU-only: the simulator's `local_sensing` defaults to the CPU `pcl_render_node`, and the GPU is down anyway.

The benchmark flies the upstream `kino_replan.launch` world in closed loop over 10 seeded maps. It sweeps the search
resolution (`search/resolution_astar`, the "Res." column of the paper's Table I) over 0.04/0.1/0.2/1.0 m and reports success/collision rate,
flight time, path length, per-stage planning time, control/jerk cost and commanded per-axis limits. At the
upstream resolution of 0.1 m, kino_replan reached the goal collision-free in 10/10 flights, with 1.6 ms of total planning time per replan.
The resolution trend matches the paper. Coarser grids make the search cheaper but lower its success rate (92.9% search success and
9/10 flights at 1.0 m vs 100% and 10/10 at 0.04–0.2 m; the paper reports 77.8% vs 100%) and raise the control cost.

## Repository
- `fast_planner/path_searching/src/kinodynamic_astar.cpp`: hybrid-state A* over acceleration primitives (RA-L Sect. III).
- `fast_planner/bspline_opt`: NLopt B-spline optimiser (smoothness + ESDF distance + feasibility); `fast_planner/bspline`:
  non-uniform B-spline with `reallocateTime()` (iterative time adjustment, Alg. 2).
- `fast_planner/plan_manage`: `FastPlannerManager::kinodynamicReplan`, `kino_replan_fsm`, `kino_replan.launch`/`kino_algorithm.xml`.
- `uav_simulator`: random-forest map, SO(3) quadrotor simulator and controller, CPU depth/cloud renderer.
- The upstream demo is interactive (RViz 2D Nav Goal). There are no tests and no Docker files. The repo hosts several papers.

## Steps
1. Read the ICRA 2020 replication (log, Dockerfile, docker/) and the paper (arXiv 1907.01531). The paper's evaluation
   has three parts. (a) Table I compares the path search against [23] (Liu et al., LQMT search-based planning) on a known
   40x40x5 m map with 100 obstacles, vmax 3, amax 2, at search resolutions 0.04/0.2/1.0 m, reporting compute time, trajectory time, control cost and success rate.
   (b) Table II compares the optimiser against the authors' previous gradient-based method [13] (integral of jerk², compute time).
   (c) It reports real-world flights. [13] is not open source. [23] is open source (mpl_ros), but it is a separate code base with no common
   harness here, so the baselines were not run (see Limitations). The reproducible part is the proposed pipeline itself and its resolution sweep.
2. Copied the ICRA Dockerfile (same build: Melodic + NLopt 2.7.1 + catkin_make -j3 + `FP_MAP_SEED` patch). The build was fully cached (2 s).
   New RA-L files: `docker/launch/bench.launch` is the upstream `kino_replan.launch` without RViz (150 pillars + 10 rings, vmax 3,
   amax 2), with `res_astar:=` overriding `search/resolution_astar` and the controller-mass fix.
   `docker/monitor.py` is the ICRA monitor (take-off, goal, KD-tree clearance) extended with commanded-trajectory metrics from
   `/planning/pos_cmd`: ∫|a|²dt, ∫|da/dt|²dt, and max per-axis commanded vel/acc.
   `docker/summarize.py` parses `[kino replan]: time/search/optimize/adjust time`, search success/retry/fail and reallocation ratios.
   `run_demo.sh` puts the ROS master on 11300+ROS_DOMAIN_ID = 11558.
3. A 1-seed smoke test succeeded (reached, 41 replans, 1.59 ms).
4. Full sweep, 10 seeds x 4 resolutions, in the upstream world (no floor), took 18.5 min (load average 8.4 -> 7.2 on 16 cores).
   At 0.04 m, 2/10 flights ended in "collision" with the drone sitting at z=0. The trajectory CSV of seed 3 shows the drone deliberately descending
   from z=1.3 to 0 under a ring and then stuck against a pillar for 25 s while replanning every cycle.
   Cause: the simulated world has no floor, so the depth sensor never sees the ground. `sdf_map/ground_height=-1` makes
   z∈[-1,0] part of the free map, so the kinodynamic search routes below the simulator's floor, where the drone is clamped at z=0.
   (The kino failures in the ICRA log have the same cause.)
5. Fix, docker-side only: `docker/patch_ground.sh` patches the image copy of `random_forest_sensing.cpp`. With env `FP_GROUND=1`
   it adds one layer of points at z=-0.05 (a 40x20 m floor, +80k points) that the CPU depth renderer sees like a real sensor would.
   It is an incremental rebuild of `random_forest` only, 8 s. `GROUND=1` is the default, and `GROUND=0` gives the upstream world. Seeds 3 and 10 at 0.04 m then reached the goal.
6. Full sweep with the ground plane, 10 seeds x 4 resolutions, took 18.6 min (load average 6.5 -> 4.1). Then the default `docker run` (5 seeds, res 0.1):
   5/5, PASS, 2.4 min (load average 4.2-4.8).

## Result
With the ground plane (default), 10 seeds per resolution, load average 4–6.5 on 16 cores:
```
[demo] res 0.04 reached 10/10 (collision 0)  flight_time 16.57 s  length 42.096 m  min_clear 0.342 m  max_speed 3.25 m/s
[demo] res 0.04 planning total 1.473 ms (search 0.244 [max 0.87], B-spline opt 1.218, time adjust 0.011), plans/trial 32.5, search success 325/325, realloc ratio 1.02
[demo] res 0.04 commanded int|a|^2 21.255 m2/s3, int|jerk|^2 104.16 m2/s5, max per-axis cmd vel 3.0 m/s, acc 2.24 m/s2
[demo] res 0.1  reached 10/10 (collision 0)  flight_time 17.312 s  length 41.754 m  min_clear 0.354 m  max_speed 3.098 m/s
[demo] res 0.1  planning total 1.626 ms (search 0.236 [max 1.06], B-spline opt 1.381, time adjust 0.009), plans/trial 33.3, search success 333/333, realloc ratio 1.019
[demo] res 0.1  commanded int|a|^2 22.148 m2/s3, int|jerk|^2 127.203 m2/s5, max per-axis cmd vel 3.0 m/s, acc 2.07 m/s2
[demo] res 0.2  reached 10/10 (collision 0)  flight_time 16.884 s  length 41.823 m  min_clear 0.283 m  max_speed 3.114 m/s
[demo] res 0.2  planning total 1.526 ms (search 0.22 [max 1.04], B-spline opt 1.298, time adjust 0.009), plans/trial 38.0, search success 380/380, realloc ratio 1.03
[demo] res 0.2  commanded int|a|^2 20.869 m2/s3, int|jerk|^2 160.185 m2/s5, max per-axis cmd vel 3.0 m/s, acc 2.7 m/s2
[demo] res 1.0  reached 9/10 (collision 1)  flight_time 16.164 s  length 40.72 m  min_clear 0.382 m  max_speed 3.224 m/s
[demo] res 1.0  planning total 1.663 ms (search 0.162 [max 0.61], B-spline opt 1.493, time adjust 0.009), plans/trial 31.6, search success 316/340, realloc ratio 1.015
[demo] res 1.0  commanded int|a|^2 18.92 m2/s3, int|jerk|^2 277.644 m2/s5, max per-axis cmd vel 3.0 m/s, acc 2.01 m/s2
[demo] RESULT: PASS (kino_replan res 0.1 reached the goal collision-free in 10/10 flights, need >= 80%)
```
The single failure at 1.0 m (seed 10) is a collision at x=-7.1, z=0.64 after 6.6 s (clearance 0.099 m). It is a real clip of an obstacle by the coarse-grid path.

Upstream world (no floor, GROUND=0 equivalent, earlier image), 10 seeds, load average 7–10:
reached 8/10 (0.04 m; 2 floor-stuck "collisions"), 10/10 (0.1), 10/10 (0.2), 10/10 (1.0); search success 100/100/100/91.8%;
planning total 1.76/1.61/1.92/1.49 ms.

Comparison with the paper:
| | paper Table I (known 40x40x5 m map, global search) | here (closed-loop receding horizon, 7 m search horizon) |
|---|---|---|
| search time | 4.7 ms (0.04 m), 1.8 ms (0.2 m), 1.7 ms (1.0 m), mean | 0.24 / 0.22 / 0.16 ms mean, max 0.87 / 1.04 / 0.61 ms |
| success | 100 / 100 / 77.8 % | search 100 / 100 / 92.9 %; flights 10/10, 10/10, 9/10 |
| control cost trend | rises as grid coarsens (14.4 -> 15.1 -> 16.2) | ∫|jerk|² rises 104 -> 160 -> 278 m²/s⁵ (∫|a|² roughly flat ~19–22) |
| optimisation time | ~1 ms (Table II, vs 10 ms for [13]) | B-spline opt 1.2–1.5 ms per replan |
| time adjustment | Alg. 2 keeps limits | adjust 0.01 ms, reallocation ratio 1.02–1.03, commanded per-axis vel ≤ 3.0 m/s |

The search is cheaper than in the paper because the closed-loop planner searches only a ~7 m horizon in a partially known map,
not a full 40 m global query. The qualitative claims hold: millisecond-level replanning, 100% search success at
fine resolutions dropping at 1.0 m, smoother results at fine grids, and velocities kept within limits by the time adjustment.

## How to reproduce
```
git clone -b osrr-replication-ral2019 https://github.com/OpenSourceRoboticsRepos/HKUST-Aerial-Robotics__Fast-Planner.git
cd HKUST-Aerial-Robotics__Fast-Planner
docker build --progress=plain -t osrr/hkust-aerial-robotics__fast-planner:ral2019 .
docker run --rm --name osrr_fastplanner_ral19 -e ROS_DOMAIN_ID=258 osrr/hkust-aerial-robotics__fast-planner:ral2019     # 5 seeds, res 0.1, ~2.5 min
docker run --rm --name osrr_fastplanner_ral19 -e ROS_DOMAIN_ID=258 -e SEEDS="1 2 3 4 5 6 7 8 9 10" -e RES="0.04 0.1 0.2 1.0" \
    -v /some/dir:/tmp/fp_demo osrr/hkust-aerial-robotics__fast-planner:ral2019                                      # ~19 min
# upstream world/simulator: -e GROUND=0 -e CTRL_MASS=0.74 -e TAKEOFF_Z=0
```
Build logs and run outputs: /data/ecervera/replication_scratch/HKUST-Aerial-Robotics__Fast-Planner_ral2019/
(build.log, build2.log, sweep.log + sweep/ [no floor], sweep_ground.log + sweep_ground/, default.log, *_uptime.txt, paper/).

## Limitations / notes
- The baselines were not run. Table I's [23] (Liu et al., open source in the separate mpl_ros code base) would need its own
  global-search harness on a known map. Table II's [13] (Gao et al. 2017 gradient-based) has no public implementation. The
  ICRA 2020 replication of the same repo compares kino_replan with topo_replan instead.
- This is a closed-loop flight benchmark, not the paper's offline global-search comparison on a known map, so absolute search times are
  not directly comparable. Real-world flights (LiDAR/VLP-16, OptiTrack) were not reproduced.
- The jerk metric is a finite difference of the commanded acceleration at 100 Hz, including replanning switches. It is
  comparable across resolutions, but it is not the paper's per-trajectory ∫jerk².
- Commanded per-axis acceleration peaks reached 2.0–2.7 m/s² (limit 2.0): `kinodynamicReplan` caps the time adjustment at 3 iterations.
  Velocities stayed at ≤ 3.0 m/s.
- The demo uses three docker-side fixes, all switchable to upstream behaviour (GROUND=0, CTRL_MASS=0.74, TAKEOFF_Z=0).
  Without the floor, 2/10 fine-resolution flights end stuck on the simulator floor.
- The image tag is `:ral2019`, not `:demo`, so the ICRA 2020 `:demo` image of the same repo is not overwritten. The base layers are shared.
- The two full sweeps were run sequentially, and timing was taken on a shared host (load averages are noted next to each run). During the
  first sweep, one 2-trial validation container ran concurrently for ~2 min.
