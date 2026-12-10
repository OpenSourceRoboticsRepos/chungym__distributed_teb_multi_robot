# CLAUDE.md

## What this is
ROS 1 (Noetic) implementation of the **Distributed Timed Elastic Band (DTEB)** planner (Chung, Youssef, Roidl, ICRA 2022):
each robot runs `move_base` with a modified `teb_local_planner` that receives the other robots' planned
trajectories (trajectory sharing) and resolves conflicts by priority (prioritised planning / rescheduling),
predicting collisions along time-parameterised trajectories.

## Layout (catkin packages)
- `teb_local_planner/` - **git submodule** (`git@github.com:chungym/teb_local_planner.git`, commit `2e46e39`, SSH URL;
  empty unless checked out). Modified TEB: `ObstacleWithTrajectory*` msgs, params `include_obstacle_trajectory`,
  `prioritised_planning`, `priority_rescheduling`, `voronoi_exploration` (homotopy roadmap via dynamicvoronoi).
- `dynamicvoronoi/` - Voronoi / boost-graph plugins used by TEB homotopy exploration.
- `msg_merger/` - per-robot node that subscribes to the other robots' published trajectories and republishes them as
  `<ns>/move_base/TebLocalPlannerROS/dynamic_obstacles`.
- `robot_scan_matcher/` - removes robot footprints from LaserScan -> PointCloud2 (unused in the demo).
- `distributed_teb_demo/` - Stage worlds/maps (`warehouse008`, `empty`), move_base configs, launch files
  (`demo_move_base.launch` -> map_server + stage + recursive per-robot move_base + rviz) and `scripts/distribute_goals_8.py`.

## Build / run (upstream)
```
catkin build   # needs navigation, stage_ros, costmap_converter, libg2o, mbf_costmap_core, pcl_ros
roslaunch distributed_teb_demo demo_move_base.launch room:=warehouse008 nr_of_robots:=8
rosrun distributed_teb_demo distribute_goals_8.py
```

## Docker (replication)
- `Dockerfile` (ros:noetic-ros-base-focal): apt deps, clones the TEB submodule over HTTPS at the pinned commit,
  applies `docker/patch_teb_timing.py` (instrumentation only: wall time per `computeVelocityCommands` written to
  `/tmp/teb_timing/<ns>.txt`), `catkin build` Release.
- `docker/run_demo.bash` (default CMD): for each mode in `DEMO_MODES` (`dteb`, `cv_teb`) starts roscore on the port of
  `ROS_MASTER_URI`, `docker/launch/demo_headless.launch` (stageros `-g`, no RViz), runs `docker/monitor.py`
  (sends the repo's 8 goals, records results/path/time/stall/min distance), then `docker/summarise.py` prints the
  table and `[demo] RESULT: PASS|FAIL` (all goals reached and no Stage stall in the first mode).
- `cv_teb` = same planner with `include_obstacle_trajectory`, `prioritised_planning`, `priority_rescheduling` false,
  i.e. other robots treated with the stock TEB constant-velocity dynamic-obstacle model.
```
docker build --progress=plain -t osrr/chungym__distributed_teb_multi_robot:demo .
docker run --rm --name osrr_dteb -e ROS_MASTER_URI=http://localhost:11464 osrr/chungym__distributed_teb_multi_robot:demo
```
CPU only; no GPU needed.
