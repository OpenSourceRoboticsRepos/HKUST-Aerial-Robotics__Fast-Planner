# Fast-Planner (HKUST Aerial Robotics) - replication image, CPU only, headless.
# RA-L 2019 "Robust and Efficient Quadrotor Trajectory Generation for Fast Autonomous Flight":
# kinodynamic A* path searching + B-spline gradient optimisation + iterative time adjustment (kino_replan).
# The build steps are identical to the ICRA 2020 replication of the same commit (shared layer cache);
# only the docker/ demo scripts differ, so this image uses its own tag.
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/hkust-aerial-robotics__fast-planner:ral2019 .
# Run the default headless benchmark (5 random-forest maps, kino_replan, search resolution 0.1 m):
#   docker run --rm --name osrr_fastplanner_ral19 -e ROS_DOMAIN_ID=258 osrr/hkust-aerial-robotics__fast-planner:ral2019
# Options: -e SEEDS="1 2 ... 10" -e RES="0.04 0.1 0.2 1.0" (search/resolution_astar sweep, paper Table I)
#          -e TIMEOUT=60 -e CTRL_MASS=0.74 -e TAKEOFF_Z=0 (upstream simulator behaviour)
#          -e GROUND=0 (upstream world without floor; default 1 adds a ground plane the depth sensor can see)
#          -v /some/dir:/tmp/fp_demo (keep logs and per-trial trajectory CSVs)
# The ROS master listens on 11300 + ROS_DOMAIN_ID (11558) inside the container.
# The simulator uses the CPU pcl_render depth/cloud sensor (ENABLE_CUDA false, the upstream default).
FROM osrf/ros:melodic-desktop-full-bionic

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        git cmake build-essential libarmadillo-dev python-scipy python-numpy \
    && rm -rf /var/lib/apt/lists/*

# NLopt v2.7.1 as required by the README (CMake 3.10 on bionic: no -S/-B)
RUN git clone --depth 1 -b v2.7.1 https://github.com/stevengj/nlopt.git /tmp/nlopt \
    && mkdir /tmp/nlopt/build && cd /tmp/nlopt/build && cmake .. -DCMAKE_BUILD_TYPE=Release \
         -DNLOPT_PYTHON=OFF -DNLOPT_OCTAVE=OFF -DNLOPT_MATLAB=OFF -DNLOPT_GUILE=OFF -DNLOPT_SWIG=OFF \
    && make -C /tmp/nlopt/build -j3 install && ldconfig && rm -rf /tmp/nlopt

COPY fast_planner /catkin_ws/src/Fast-Planner/fast_planner
COPY uav_simulator /catkin_ws/src/Fast-Planner/uav_simulator
# Replication patch (image copy only): make the random map reproducible via env FP_MAP_SEED
RUN sed -i 's/^default_random_engine eng(rd());/default_random_engine eng(getenv("FP_MAP_SEED") ? (unsigned)atoi(getenv("FP_MAP_SEED")) : rd());/' \
        /catkin_ws/src/Fast-Planner/uav_simulator/map_generator/src/random_forest_sensing.cpp \
    && grep -q FP_MAP_SEED /catkin_ws/src/Fast-Planner/uav_simulator/map_generator/src/random_forest_sensing.cpp
RUN . /opt/ros/melodic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

# RA-L replication: optional ground plane (env FP_GROUND=1) in the random-forest map; incremental rebuild
COPY docker/patch_ground.sh /tmp/patch_ground.sh
RUN /tmp/patch_ground.sh && sed -n '/FP_GROUND/,+8p' /catkin_ws/src/Fast-Planner/uav_simulator/map_generator/src/random_forest_sensing.cpp \
    && . /opt/ros/melodic/setup.sh && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

COPY docker /opt/demo
ENV ROS_DOMAIN_ID=258
CMD ["/opt/demo/run_demo.sh"]
