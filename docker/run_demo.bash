#!/usr/bin/env bash
# Headless DTEB demo: for each mode, start roscore (port from ROS_MASTER_URI), Stage (-g) + 8 move_base
# with the distributed TEB planner, send the repo's distribute_goals_8.py goals, evaluate, summarise.
set -u
source /ws/devel/setup.bash
MODES="${DEMO_MODES:-dteb cv_teb}"; TIMEOUT="${DEMO_TIMEOUT:-150}"
N="${DEMO_ROBOTS:-8}"; ROOM="${DEMO_ROOM:-warehouse008}"
PORT="$(echo "${ROS_MASTER_URI:-http://localhost:11311}" | sed 's/.*://')"
OUT=/tmp/dteb_demo; mkdir -p $OUT
GOALS=$(rospack find distributed_teb_demo)/scripts/distribute_goals_8.py
for MODE in $MODES; do
  case $MODE in dteb) TRAJ=true; PRIO=true;; cv_teb) TRAJ=false; PRIO=false;; *) echo "bad mode $MODE"; exit 2;; esac
  echo "=== [demo] mode=$MODE (include_obstacle_trajectory=$TRAJ prioritised_planning=$PRIO), $N robots, $ROOM ==="
  rm -rf /tmp/teb_timing; mkdir -p /tmp/teb_timing
  roscore -p $PORT >$OUT/roscore_$MODE.log 2>&1 &
  CORE=$!; sleep 4
  roslaunch -p $PORT /ws/docker/launch/demo_headless.launch room:=$ROOM nr_of_robots:=$N traj:=$TRAJ prio:=$PRIO \
     >$OUT/launch_$MODE.log 2>&1 &
  LAUNCH=$!
  timeout $((TIMEOUT + 300)) python3 /ws/docker/monitor.py $N $TIMEOUT $OUT/result_$MODE.json $GOALS
  mkdir -p $OUT/timing_$MODE; cp /tmp/teb_timing/*.txt $OUT/timing_$MODE/ 2>/dev/null
  kill -INT $LAUNCH; wait $LAUNCH 2>/dev/null; kill -INT $CORE; wait $CORE 2>/dev/null; sleep 2
done
python3 /ws/docker/summarise.py $OUT $MODES
