#!/bin/bash
# Replication patch (image copy only): optional ground plane in the random-forest map (env FP_GROUND=1).
# Upstream the simulated world has no floor: the depth sensor never sees the ground, and with
# sdf_map/ground_height=-1 the kinodynamic search treats z in [-1,0] as free, so the planner may route the drone
# below the simulator floor (z=0, where the drone is clamped) and it ends stuck on the ground against obstacles.
# With FP_GROUND=1 one layer of points at z=-0.05 (voxel [-0.1,0)) is added, so the CPU depth renderer sees
# the floor like a real sensor would.
set -e
F=/catkin_ws/src/Fast-Planner/uav_simulator/map_generator/src/random_forest_sensing.cpp
sed -i '0,/^  cloudMap.width = cloudMap.points.size();/s//  if (getenv("FP_GROUND") \&\& atoi(getenv("FP_GROUND"))) {\n    for (double gx = -_x_size \/ 2.0; gx < _x_size \/ 2.0; gx += _resolution)\n      for (double gy = -_y_size \/ 2.0; gy < _y_size \/ 2.0; gy += _resolution) {\n        pcl::PointXYZ g; g.x = gx + _resolution \/ 2.0; g.y = gy + _resolution \/ 2.0; g.z = -_resolution \/ 2.0;\n        cloudMap.points.push_back(g);\n      }\n    ROS_WARN("FP_GROUND: ground plane added");\n  }\n  cloudMap.width = cloudMap.points.size();/' "$F"
grep -q FP_GROUND "$F"
