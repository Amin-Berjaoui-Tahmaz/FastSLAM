# FastSLAM and a grid planner in MATLAB, on a Husky in Gazebo

![Husky following the planned path in Gazebo (4x speed)](docs/astar_husky.gif)

*The Husky drives a path planned on an occupancy grid of the playpen world (4x speed).*

TU Delft course project. Everything is written from scratch in MATLAB and talks to a simulated Clearpath Husky over ROS (`rosinit`, `/husky_velocity_controller/cmd_vel`, `/odom`, `/scan`).

## FastSLAM (`FastSLAM/`)

A particle filter where every particle carries its own pose and its own map.

- **40 particles**, each with a 200 × 200 occupancy grid at 0.1 m per cell (20 × 20 m)
- **Motion model:** odometry-based sampling with four noise parameters (`Sample_motion_model.m`)
- **Mapping:** inverse range-sensor model on the 720-beam lidar scan, updating each particle's grid (`inverseRangeSensorModelNew.m`)
- **Weighting:** beam model mixing hit / short / max / random readings, using ray casting on that particle's own map (`measurement_model_map.m`, `castraysmodified.m`)
- **Resampling** in proportion to the weights. The best particle gives the pose and map estimate

## Grid planner (`A* path planner/`)

Plans on the occupancy grid and sends velocity commands to follow the path.

- 8-connected grid search toward the goal, with cells that fail the check marked closed when the search gets stuck
- Any cell within 1 m of an obstacle is blocked: 0.5 m for the Husky's width plus 0.5 m clearance

Strictly speaking the search ranks cells only by distance to goal (h), with no path cost (g). That makes it greedy best-first rather than full A*. It finds a path quickly in this map, but not always the shortest one.

## Run it

Needs MATLAB with the ROS Toolbox and a ROS machine running the Husky Gazebo simulation. Set `ROS_MASTER_URI` in `FastSLAM/mainCodeProject.m`, then run that script.
