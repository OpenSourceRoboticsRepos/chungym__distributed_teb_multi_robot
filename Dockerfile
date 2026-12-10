# Distributed TEB (DTEB) multi-robot planner (ICRA 2022) -- headless Stage demo, ROS 1 Noetic, CPU only.
#
# Build (from the repository root):
#   docker build --progress=plain -t osrr/chungym__distributed_teb_multi_robot:demo .
# Run the default demo (8 robots swap rows in the warehouse008 map, DTEB vs. constant-velocity TEB baseline):
#   docker run --rm --name osrr_dteb -e ROS_MASTER_URI=http://localhost:11464 \
#       osrr/chungym__distributed_teb_multi_robot:demo
# Options (env vars): DEMO_MODES="dteb cv_teb" (dteb = trajectory sharing + priorities, the paper;
#   cv_teb = same planner with trajectory sharing and prioritisation disabled -> stock TEB
#   constant-velocity dynamic-obstacle model), DEMO_TIMEOUT=150 (sim seconds per run),
#   DEMO_ROBOTS=8, DEMO_ROOM=warehouse008.
# Stage runs in real time (stageros -g); on a heavily loaded host the 10 Hz TEB loop misses its rate.
# Prints per-robot goal status, path length, travel time, Stage stall (collision) flags, min
# inter-robot distance, TEB computeVelocityCommands wall time per cycle, and "[demo] RESULT: PASS|FAIL".
#
# The teb_local_planner git submodule (git@github.com:chungym/teb_local_planner.git, SSH URL) is not
# checked out in the repository; it is cloned here over HTTPS at the pinned submodule commit.
FROM ros:noetic-ros-base-focal

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      git python3-catkin-tools build-essential \
      ros-noetic-navigation ros-noetic-stage-ros ros-noetic-costmap-converter ros-noetic-libg2o \
      ros-noetic-mbf-costmap-core ros-noetic-mbf-msgs ros-noetic-pcl-ros ros-noetic-tf2-eigen \
      ros-noetic-tf2-geometry-msgs ros-noetic-interactive-markers ros-noetic-dynamic-reconfigure \
      ros-noetic-cmake-modules libsuitesparse-dev libboost-graph-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws/src
COPY distributed_teb_demo distributed_teb_demo
COPY dynamicvoronoi dynamicvoronoi
COPY msg_merger msg_merger
COPY robot_scan_matcher robot_scan_matcher
RUN git clone https://github.com/chungym/teb_local_planner.git teb_local_planner \
    && cd teb_local_planner && git checkout 2e46e39275ffdca591fc891170eeb4f13abbaf7a
# Instrumentation only: log wall time of every computeVelocityCommands() call to /tmp/teb_timing/<ns>.txt
COPY docker/patch_teb_timing.py /ws/patch_teb_timing.py
RUN python3 /ws/patch_teb_timing.py /ws/src/teb_local_planner/src/teb_local_planner_ros.cpp

WORKDIR /ws
RUN source /opt/ros/noetic/setup.bash \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j8 --no-status

COPY docker /ws/docker
RUN chmod +x /ws/docker/*.bash /ws/docker/*.py
ENV ROS_MASTER_URI=http://localhost:11464
CMD ["/ws/docker/run_demo.bash"]
