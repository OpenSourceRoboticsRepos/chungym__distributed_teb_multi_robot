---
venue: ICRA
year: 2022
repo: chungym__distributed_teb_multi_robot
url: https://github.com/chungym/distributed_teb_multi_robot
commit: b2f814d
paper: "Distributed Timed Elastic Band (DTEB) Planner: Trajectory Sharing and Collision Prediction for Multi-Robot Systems"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.bash, docker/monitor.py, docker/summarise.py, docker/patch_teb_timing.py, docker/launch/demo_headless.launch, docker/launch/move_base_recursive_headless.launch
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (warehouse008 Stage map/world)
demo: 8 Pioneer robots in Stage (headless, real time) swap rows in the warehouse008 map with the repo's distribute_goals_8.py goals; DTEB vs. constant-velocity TEB baseline; per-robot status/path/time, Stage stall, min distance, TEB cycle time
run_command: docker build --progress=plain -t osrr/chungym__distributed_teb_multi_robot:demo . && docker run --rm --name osrr_dteb -e ROS_MASTER_URI=http://localhost:11464 osrr/chungym__distributed_teb_multi_robot:demo
result: partial
result_detail: "Run 1 (host load ~50): DTEB 8/8 goals in 1 of 5 runs, 6/8 in 4, TEB cycle median 81-109 ms. Rerun 2026-12-10 idle host --cpus 8: demo saturates 8 cores, TEB median 301-325 ms, DTEB 1-4/8 goals, CV-TEB 6/8. Uncapped (16 cores): demo saturates all 16 (~1530 % CPU, load 26-34), TEB cycles that optimise take ~25-35 ms but TF extrapolation/global-planner failures explode, DTEB 0/8 goals in 3 runs, CV-TEB 4/8 (TEB median 21.5 ms, makespan 14.4 s); 0 collisions in all runs; paper 20.75 ms, 22.8 s, 8/8"
fixes: "teb_local_planner submodule (SSH URL, not checked out) cloned over HTTPS at pinned commit 2e46e39; stageros -g headless launch without RViz; goal script fire-and-forget publish lost goals under load -> monitor publishes the script goal list after subscribers connect and re-sends unaccepted goals; timing instrumentation patch in TEB (Docker build only); rerun: none (image rebuilt from cache, unchanged); uncapped rerun: none"
image_size: 4.24 GB
build_minutes: 4
work_minutes: 45
date: "2026-12-10"
---

## Summary
The DTEB planner (modified `teb_local_planner` + `msg_merger` + `dynamicvoronoi`) builds cleanly on ROS Noetic
and the paper's 8-robot warehouse scenario (opposite goals, Sec. IV-B) runs headless in Stage on the CPU.
In 5 DTEB runs there were no collisions (no Stage stall, minimum robot-centre distance 0.34-0.53 m, robot
body ~0.51 m wide). All 8 goals were reached in 1 run. In the other 4 runs, 6/8 were reached: two robots
deadlocked or wandered (mostly robot_3/robot_4, which meet head-on in the right column). Travel times and TEB
cycle times are about 4-5x the paper's. The host was heavily loaded by parallel jobs (load average 42-58 on 16
cores). The per-robot TEB cycle (~100 ms median) took longer than the 10 Hz control period, so move_base kept
missing its rate. Stage does not slow down to compensate, unlike the paper, which ran Stage at 60 % speed.
The result is therefore `partial`: the method runs and avoids collisions, but deadlocks are not resolved
reliably and the paper's timing could not be reproduced on this loaded machine.
A rerun on 2026-12-10 tested whether the shortfall came from host load (see "Rerun" below). It did not:
the host was idle before each run (load ~1-3), but the demo alone drives the load to 17-30. With the
container capped at `--cpus 8`, it used all 8 cores. The TEB cycle median rose to ~300 ms and DTEB reached
only 1-4/8 goals in 5 runs (CV-TEB 6/8), still with 0 collisions. The 8-robot scenario needs more than 8
cores at real-time Stage speed in this setup, so the paper's 20.75 ms cycle and 22.8 s makespan remain
unreproduced. The result stays `partial`.
A final uncapped test on the idle host (all 16 cores, 3 DTEB runs + 1 CV-TEB run) also failed to reach the
paper's numbers. The demo then saturated the whole host (~1530 % container CPU, load 26-34). TEB optimisation
cycles dropped to ~25-35 ms (CV-TEB median 21.5 ms, close to the paper's 20.75 ms), but in DTEB mode
TF extrapolation errors and failed global-planner calls grew 100-fold and robots moved only 5-14 m. DTEB
reached 0/8 goals in all 3 runs and CV-TEB reached 4/8. More cores alone do not recover the paper's behaviour
in this real-time Stage setup, so the result stays `partial`.

## Repository
- Catkin packages: `distributed_teb_demo` (Stage maps/worlds, move_base configs, launch, `distribute_goals_8.py`),
  `msg_merger` (re-publishes other robots' trajectories as `dynamic_obstacles`), `dynamicvoronoi` (Voronoi
  roadmap for homotopy exploration), `robot_scan_matcher` (unused in the demo).
- `teb_local_planner` is a git submodule (`git@github.com:chungym/teb_local_planner.git`, commit `2e46e39`, "Multi-robot").
  It was empty in the checkout because the SSH URL needs credentials.
- No Dockerfile, no tests for the multi-robot part.

## Steps
1. Read README/launch files. Upstream demo: `roslaunch distributed_teb_demo demo_move_base.launch room:=warehouse008 nr_of_robots:=8` + `rosrun distributed_teb_demo distribute_goals_8.py` (with RViz and Stage GUI).
2. Dockerfile on `ros:noetic-ros-base-focal`: apt `navigation`, `stage-ros`, `costmap-converter`, `libg2o`, `mbf-*`, `pcl-ros`.
   The submodule is cloned over HTTPS at the pinned commit. `docker/patch_teb_timing.py` adds a scope timer to
   `TebLocalPlannerROS::computeVelocityCommands` that writes wall ms per cycle to `/tmp/teb_timing/<ns>.txt`.
   `catkin build` in Release built all 6 packages on the first try (teb_local_planner took ~73 s).
3. Headless launch copies (`docker/launch/`): stageros `-g`, no RViz, args `traj`/`prio` that override
   `include_obstacle_trajectory`, `prioritised_planning` and `priority_rescheduling`.
   - Mode `dteb`: the repo's configuration.
   - Mode `cv_teb`: these three set to false. Other robots are then handled with the stock TEB constant-velocity
     dynamic-obstacle model, the closest available "original TEB" comparison.
   The local costmap has only the static layer, so without msg_merger the robots would not see each other at all.
4. `docker/monitor.py` records, per robot:
   - move_base result
   - travel time from goal acceptance, in sim time
   - path length from `base_pose_ground_truth`
   - Stage `/robot_i/stalled` (body contact)
   - minimum pairwise distance
5. Run 1: dteb 6/8, cv_teb 5/8, 0 stalls. Run 2: cv_teb received no goals at all, and 1 robot in dteb had none.
   Cause: `distribute_goals_8.py` sleeps 2 s and publishes once, without checking that subscribers are connected.
   Fix: the monitor imports the script, captures its goal list (monkeypatched `sendGoals`), publishes the goals
   once the subscribers are connected, and re-sends any that move_base did not accept. Afterwards 8/8 goals were
   accepted every time.
6. Tried to slow Stage down to compensate for CPU load, as the paper ran it at 60 %. Added a `speedup 0.5` world
   property, first with `-g`, then with the Stage GUI under Xvfb. Sim time still advanced 1:1 with wall time, so
   the change was reverted. That GUI run, run 4, reached 8/8 goals with 0 stalls.
7. Final default run (run 5, both modes); output below.

## Result
Final default run (`docker run ...`, exit code 1 because the dteb run did not reach all goals):
```
[demo] ---- mode dteb (sim 150.0s, wall 150.0s) ----
[demo] robot_0  SUCCEEDED     54.3    21.15      0.03      0
[demo] robot_1  SUCCEEDED     84.2    22.39      0.07      0
[demo] robot_2  SUCCEEDED     57.7    15.67      0.09      0
[demo] robot_3  TIMEOUT          -    28.28      8.58      0
[demo] robot_4  TIMEOUT          -    38.55      7.60      0
[demo] robot_5  SUCCEEDED     45.3    17.99      0.03      0
[demo] robot_6  SUCCEEDED     48.2    20.22      0.07      0
[demo] robot_7  SUCCEEDED     54.9    22.34      0.05      0
[demo] dteb: goals reached 6/8, robots with stall(contact) 0, min inter-robot centre dist 0.49 m ['robot_1', 'robot_6']
[demo] dteb: travel time mean 57.4 s max 84.2 s (makespan); path length mean 19.96 m total 119.76 m
[demo] dteb: TEB cycle (computeVelocityCommands) wall time: n=5012 mean 122.0 ms median 109.2 ms p95 256.5 ms max 635.1 ms
[demo] cv_teb: goals reached 7/8, robots with stall(contact) 0, min inter-robot centre dist 0.48 m ['robot_0', 'robot_7']
[demo] cv_teb: travel time mean 82.9 s max 127.4 s (makespan); path length mean 22.06 m total 154.40 m
[demo] cv_teb: TEB cycle (computeVelocityCommands) wall time: n=4943 mean 141.3 ms median 124.4 ms p95 313.8 ms max 694.4 ms
[demo] RESULT: FAIL (criterion: all goals reached, no Stage stall, in mode dteb)
```
All DTEB runs (8 robots, opposite goals, 150 s sim timeout unless noted):

| run | goals | stalls | makespan (s) | total path (m), succeeded robots | TEB cycle median (ms) |
|---|---|---|---|---|---|
| 1 | 6/8 | 0 | 68.6 | 107.3 (6 robots) | 102.8 |
| 2 | 6/8 (1 goal lost) | 0 | 93.8 | 160.5 | 81.2 |
| 3 | 6/8 | 0 | 79.1 | 124.0 | 101.6 |
| 4 (Stage GUI/Xvfb, 100 s) | **8/8** | 0 | 96.1 | 190.6 | 85.8 |
| 5 (final) | 6/8 | 0 | 84.2 | 119.8 | 109.2 |

Paper (Table II, opposite goals): total distance 110.10 ± 3.94 m, time to finish 22.80 ± 2.09 s, computation
20.75 ± 9.09 ms per robot (Xeon X5675, Stage at 60 % speed). The paper gives no numbers for the original TEB.
The CV-TEB baseline here reached 5/8 (run 1) and 7/8 (run 5), with 0 stalls and longer travel times
(makespan 124-127 s).

## How to reproduce
```
git clone --recurse-submodules -b osrr-replication https://github.com/OpenSourceRoboticsRepos/chungym__distributed_teb_multi_robot.git
cd chungym__distributed_teb_multi_robot
docker build --progress=plain -t osrr/chungym__distributed_teb_multi_robot:demo .
docker run --rm --name osrr_dteb -e ROS_MASTER_URI=http://localhost:11464 osrr/chungym__distributed_teb_multi_robot:demo
# options: -e DEMO_MODES=dteb  -e DEMO_TIMEOUT=150  ; mount -v <dir>:/tmp/dteb_demo to keep logs/JSON/timings
```

## Limitations / notes
- CPU only, GPU not used or needed. The host was shared with many parallel replications (load average ~50 on 16
  cores). The TEB cycle (5 inner × 4 outer iterations, homotopy classes with 2 threads, 8 planners) exceeded the
  100 ms control period. Thousands of "Control loop missed its desired rate" warnings appeared per run. This
  likely explains both the slower motion and the unresolved head-on deadlocks. Re-run on an idle machine before
  drawing conclusions about the method.
- Stage `speedup` had no effect with stageros in either `-g` or GUI/Xvfb mode, so the paper's 60 % sim speed
  could not be reproduced.
- Collision detection uses Stage's stall flag (body contact) plus the minimum centre distance. No contact was ever
  recorded.
- `cv_teb` is not the unmodified upstream TEB. It is the DTEB fork with trajectory sharing and prioritisation
  turned off, which leaves TEB's constant-velocity dynamic-obstacle prediction.
- `robot_scan_matcher` is built but unused, because it is commented out in the upstream launch.
- The global planner is navfn: the repo's `move_base_params.yaml` (GlobalPlanner) is not loaded by the upstream launch.

## Rerun (2026-12-10): DTEB 8 robots x5 and CV-TEB on an idle host, --cpus 8
Goal: check whether the first run's slow TEB cycles (81-109 ms vs paper 20.75 ms), long makespans and
head-on deadlocks were caused by host load (~50 on 16 cores from parallel jobs).
- The image was gone and was rebuilt from the unchanged Dockerfile (all layers cached).
- No other replication ran in parallel. Before each run, I waited until the 1-min load average was below 3,
  then checked it was below 6.
- Each run used `docker run --rm --cpus 8 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_MASTER_URI=http://localhost:11760 -e DEMO_MODES=dteb|cv_teb -v <out>:/tmp/dteb_demo ...`,
  with the default 150 s sim timeout and real-time Stage.
- The first run had no CPU cap.
- Logs are in the scratch dir (`rerun_d1..d5`, `rerun_c1`).

| run | mode | load before (1/5/15 min) | load after | goals | stalls | min dist (m) | makespan (s) | TEB cycle median / p95 (ms) |
|---|---|---|---|---|---|---|---|---|
| d1 | dteb | 1.04 / 1.44 / 1.64 | 20.62 / 8.60 / 4.19 | 3/8 | 0 | 0.72 | 144.9 | 305.3 / 575.4 |
| d2 | dteb | 2.85 / 7.40 / 4.73 | 30.31 / 16.44 / 8.50 | 1/8 | 0 | 0.57 | 123.4 | 325.3 / 601.1 |
| d3 | dteb | 2.93 / 10.29 / 7.31 | 25.93 / 16.10 / 9.88 | 2/8 | 0 | 0.77 | 123.2 | 301.1 / 516.3 |
| d4 | dteb | 2.94 / 10.32 / 8.57 | 8.47 / 7.93 / 7.83 | 4/8 | 0 | 0.56 | 148.8 | 312.1 / 556.8 |
| d5 | dteb | 2.86 / 6.37 / 7.30 | 17.58 / 8.63 / 7.80 | 1/8 | 0 | 0.70 | 80.3 | 303.1 / 507.9 |
| c1 | cv_teb | 2.82 / 5.98 / 6.93 | 26.72 / 15.68 / 10.49 | 6/8 | 0 | 0.52 | 149.4 | 302.0 / 482.1 |

(5- and 15-min load before d2-c1 still include the previous run. Makespan is over the robots that succeeded.)
In every run move_base logged 6400-7900 "Control loop missed its desired rate" warnings.

Diagnosis:
- During a run, `docker stats` showed the container at 802-805 % CPU, pinned at the 8-CPU cap. The host
  outside the container stayed idle: in `top`, 98 % idle just after a run, and no other heavy processes.
- `ps` after ~50 s of a run gave the CPU time per process:
  - each of the 8 move_base: ~35 s (TEB with homotopy-class planning, multithreaded; costmaps)
  - stageros: 32 s
  - rosmaster: 16 s
  - each msg_merger: ~3 s
- The build is Release, without OpenMP (no libgomp, so no spin-waiting threads).
- The CPU demand is real work from 8 planners at 10 Hz in real time. The high load in the first replication
  was therefore largely self-generated: these runs show the same demo alone pushing the load to 17-30.

Comparison:
- First run, no CPU cap on a shared 16-core host: TEB median 81-109 ms, DTEB 6/8 goals (one run 8/8).
- Rerun capped at 8 cores: ~300 ms, 1-4/8 goals.
- Paper: 20.75 ± 9.09 ms, all robots finish, 22.8 s.
- Goal completion tracks planner latency. Slower cycles bring more deadlocks and wandering, mainly in the
  robot_3/robot_4 head-on pair.
- CV-TEB reached 6/8 in this rerun, with cycle times similar to DTEB's. DTEB did worse here, probably because
  its prioritised planning and trajectory sharing need fresh trajectories from the other robots.
- Collision avoidance held in all 11 runs: 0 Stage stalls, minimum centre distance >= 0.52 m.

Conclusion: the first run's numbers did not come from other users' load. The scenario as configured needs
roughly 10+ cores at real-time speed. The paper ran Stage at 60 % speed, which this setup cannot reproduce
because `speedup` is ignored. With at most 8 cores the paper's timing cannot be approached. The result stays
`partial`. Two further tests were not done: running with no CPU cap (all 16 cores) on an idle host, which
the 8-CPU limit of this rerun excluded, and reducing the planner's per-cycle work, which would no longer be
the paper's configuration.

### Uncapped run (all 16 cores)
The user authorised one more test without the CPU cap, to decide whether the paper's timing (TEB cycle
20.75 ms, makespan 22.8 s, 8/8 goals) is reachable when the demo gets enough cores.
- Same image and options as above, but without `--cpus`:
  `docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e ROS_MASTER_URI=http://localhost:11760 -e DEMO_MODES=dteb|cv_teb -v <out>:/tmp/dteb_demo ...`.
- Before each run, I waited until the 1-min load was below 2 and checked that no other user had a heavy
  process. None appeared during the runs. Only desktop-session processes were running, all below 25 % CPU.
- During each run, `docker stats` was sampled every 30 s.
- Logs are in the scratch dir (`unc_d1..d3`, `unc_c1`, each with `.log`, `.stats` and, for d2/d3, a `.top`).

| run | mode | load before (1/5/15) | load at t=150 s | container CPU (5 samples) | goals | stalls | min dist (m) | makespan (s) | TEB cycle median / p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|
| u1 | dteb | 0.16 / 0.70 / 1.46 | 26.45 | 1359-1545 % | 0/8 | 0 | 0.32 | - | 24.5 / 44.5 |
| u2 | dteb | 1.78 / 7.46 / 5.04 | 32.15 | 1535-1549 % | 0/8 | 0 | 0.33 | - | 24.3 / 45.7 |
| u3 | dteb | 1.86 / 10.46 / 8.06 | 33.65 | 1502-1544 % | 0/8 | 0 | 0.34 | - | 1.9 / 50.4 |
| uc1 | cv_teb | 1.94 / 12.01 / 10.46 | 25.52 | 1459-1488 % | 4/8 | 0 | 0.38 | 14.4 | 21.5 / 29.6 |

In the DTEB runs, each robot travelled only 4-14 m, 3-11 m short of its goal.
In uc1, the 4 robots that succeeded took 6.7-14.4 s (sim) each.

Per-process CPU in the container 90 s into u3 (`docker top`):
- stageros: 146 %
- each of the 8 move_base: 121-128 % (12-14 threads)
- rosmaster: 70 %
- monitor: 27 %
- each static_transform_publisher and msg_merger: ~9 %

So the demo alone used ~15.3 of the 16 cores. Even with no cap, the run is CPU-bound again.

Warning counts in the launch log:

| run | TF extrapolation errors | "Unable to get starting pose" (global planner) | "Control loop missed" (typical "took") | TEB cycles n (per robot per s) | cycles < 5 ms |
|---|---|---|---|---|---|
| d1, capped at 8 | 43 | 4 773 | 3 404 (~2 s) | 3 435 (2.9) | 1 % |
| u1 | 12 943 | 99 376 | 35 354 | 47 888 (40) | 27 % |
| u2 | 26 868 | 368 884 | 29 693 (5.1-5.7 s) | 55 683 (46) | 48 % |
| u3 | 26 826 | 466 547 | 27 147 | 53 145 (44) | 50 % |
| uc1 | 1 266 | 97 | 35 773 (0.2 s) | 26 562 (22) | 5 % |

Interpretation:
- **The TEB optimisation itself reaches the paper's speed.** With all cores, the cycles that actually optimise
  (>= 5 ms) have a median of 28-36 ms in DTEB and 21.5 ms in CV-TEB. The paper reports 20.75 ± 9.09 ms.
- **DTEB as a whole does not work in real time.** A large and growing share of DTEB cycles (27-50 %) return
  in < 5 ms. These are failures: "Could not transform the global plan to the frame of the controller",
  caused by extrapolation of 0.1 s into the future on the `map -> robot_i/odom` static transform. That is one
  step of Stage's 10 Hz `/clock`.
- In the same runs, the global planner thread retried "Unable to get starting pose" 100k-470k times, and
  move_base reported control loops of ~5 s of sim time.
- The loops run much faster than in the capped runs (40-46 cycles per robot per second instead of 2.9), and
  each move_base spins at more than one core. This appears to make the TF timing race with the 10 Hz sim
  clock much more frequent, so robots barely move: 0/8 goals in all 3 runs.
- CV-TEB, without trajectory sharing or prioritisation, is much less affected: 97 global-planner failures,
  1 266 TF errors. Half its robots reached the goal quickly (makespan 14.4 s), but the head-on pairs still
  deadlocked or wandered (4/8).
- Collision avoidance still held: 0 Stage stalls in all 4 runs. The minimum centre distance fell to
  0.32-0.38 m, below the robot body width (~0.51 m) but without contact.

Conclusion:
- More cores alone do not reproduce the paper.
- Per-cycle TEB time matches the paper once cores are free.
- But with real-time Stage (10 Hz clock, `speedup` ignored) and unthrottled planner loops, the DTEB system
  degrades into TF and replanning failures and reaches 0/8 goals. The paper ran Stage at 60 % speed, which
  this setup cannot reproduce.
- Reaching the paper's 22.8 s makespan and 8/8 goals would probably need slower sim time or changes to the
  launch configuration: `/clock` rate, TF publisher period, `transform_tolerance`, `planner_frequency`. None
  of these is the repo's configuration, so they were not tried.
- The result stays `partial`. Load returned to idle after each run, and no container was left running.
