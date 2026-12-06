# Fast-Planner (HKUST Aerial Robotics) - replication image, CPU only, headless.
# ICRA 2020 "Robust Real-time UAV Replanning Using Guided Gradient-based Optimization
# and Topological Paths" (topo_replan) + RA-L 2019 kinodynamic planner (kino_replan) as baseline.
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/hkust-aerial-robotics__fast-planner:demo .
# Run the default headless benchmark (3 random-forest maps x {topo, kino}):
#   docker run --rm --name osrr_fastplanner -e ROS_DOMAIN_ID=218 \
#       osrr/hkust-aerial-robotics__fast-planner:demo
# Options: -e PLANNERS="topo" -e SEEDS="1 2 3 4 5" -e TIMEOUT=60
# The ROS master listens on 11518 (11300 + ROS_DOMAIN_ID) inside the container.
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

COPY docker /opt/demo
ENV ROS_MASTER_URI=http://localhost:11518 ROS_DOMAIN_ID=218
CMD ["/opt/demo/run_demo.sh"]
