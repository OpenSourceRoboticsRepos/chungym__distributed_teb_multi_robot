#!/usr/bin/env python3
"""Run the repo's goal script and evaluate one multi-robot run (sim time).

Per robot: move_base result status, travel time (goal accepted -> result), path length
(Stage ground truth), Stage stall flag (body contact), final distance to goal.
Global: min centre distance between any two robots. Writes a JSON summary.
"""
import json, math, sys, time
import rospy
from nav_msgs.msg import Odometry
from move_base_msgs.msg import MoveBaseActionResult, MoveBaseActionGoal

N = int(sys.argv[1]); TIMEOUT = float(sys.argv[2]); OUT = sys.argv[3]; GOAL_SCRIPT = sys.argv[4]
names = ["robot_%d" % i for i in range(N)]
pose = {n: None for n in names}; path = {n: 0.0 for n in names}
goal_t = {}; goal_xy = {}; res = {}; stalled = {n: 0 for n in names}
min_d = [float("inf"), None]

def gt_cb(msg, n):
    p = msg.pose.pose.position
    if pose[n] is not None and n in goal_t and n not in res:
        path[n] += math.hypot(p.x - pose[n][0], p.y - pose[n][1])
    pose[n] = (p.x, p.y)

def goal_cb(msg, n):
    goal_t[n] = rospy.get_time()
    g = msg.goal.target_pose.pose.position; goal_xy[n] = (g.x, g.y)

def res_cb(msg, n):
    if n in goal_t and n not in res:
        res[n] = (msg.status.status, rospy.get_time() - goal_t[n])

def stall_cb(msg, n):
    if msg.data and n in goal_t and n not in res:
        stalled[n] += 1

rospy.init_node("dteb_monitor")
for n in names:
    rospy.Subscriber("/%s/base_pose_ground_truth" % n, Odometry, gt_cb, n)
    rospy.Subscriber("/%s/move_base/goal" % n, MoveBaseActionGoal, goal_cb, n)
    rospy.Subscriber("/%s/move_base/result" % n, MoveBaseActionResult, res_cb, n)
try:
    from std_msgs.msg import Int8
    for n in names:
        rospy.Subscriber("/%s/stalled" % n, Int8, stall_cb, n)
except Exception:
    pass

w0 = time.time()
while not rospy.is_shutdown() and any(p is None for p in pose.values()):
    if time.time() - w0 > 120: print("[monitor] no ground truth"); sys.exit(2)
    time.sleep(0.2)
# give move_base nodes time to come up
while not rospy.is_shutdown():
    subs = [rospy.get_published_topics()]
    ready = all(any(t == "/%s/move_base/result" % n for t, _ in subs[0]) for n in names)
    if ready or time.time() - w0 > 120: break
    time.sleep(1.0)
time.sleep(3.0)
# Goals: taken from the repo's distribute_goals_8.py (its talker() builds the list and calls
# sendGoals). The upstream script publishes once after a 2 s sleep without checking that move_base
# is subscribed, so on a loaded host goals get lost; here we capture its list and publish each goal
# (unchanged) once the subscriber is connected, and re-send if move_base did not accept it.
import importlib.util
from geometry_msgs.msg import PoseStamped
spec = importlib.util.spec_from_file_location("goals", GOAL_SCRIPT); gm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gm)
captured = []
gm.sendGoals = lambda msg: captured.extend(msg)
gm.rospy.init_node = lambda *a, **k: None
gm.talker()
pubs = {r: rospy.Publisher(r + "/move_base_simple/goal", PoseStamped, queue_size=1, latch=True) for r, _ in captured}
print("[monitor] all %d move_base up, sending %d goals from %s" % (N, len(captured), GOAL_SCRIPT), flush=True)
def send(r, p):
    m = PoseStamped(); m.header.frame_id = "map"; m.header.stamp = rospy.Time.now(); m.pose = p
    pubs[r].publish(m)
w1 = time.time()
while not all(pubs[r].get_num_connections() > 0 for r, _ in captured) and time.time() - w1 < 60:
    time.sleep(0.2)
for r, p in captured: send(r, p)
for attempt in range(5):
    w1 = time.time()
    while len(goal_t) < len(captured) and time.time() - w1 < 10: time.sleep(0.2)
    missing = [(r, p) for r, p in captured if r not in goal_t]
    if not missing: break
    print("[monitor] re-sending goals to %s" % [r for r, _ in missing], flush=True)
    for r, p in missing: send(r, p)
print("[monitor] %d/%d goals accepted by move_base" % (len(goal_t), N), flush=True)
wall0 = time.time()
t0 = rospy.get_time(); last = -10
rate = rospy.Rate(20)
while not rospy.is_shutdown():
    ps = [pose[n] for n in names]
    for i in range(N):
        for j in range(i + 1, N):
            d = math.hypot(ps[i][0] - ps[j][0], ps[i][1] - ps[j][1])
            if d < min_d[0]: min_d[:] = [d, (names[i], names[j])]
    el = rospy.get_time() - t0
    if el - last >= 10:
        last = el
        print("[monitor] t=%5.1fs sim (%5.1fs wall): %d/%d results" % (el, time.time() - wall0, len(res), N), flush=True)
    if len(res) == N or el > TIMEOUT: break
    rate.sleep()

out = {"robots": {}, "min_inter_robot_dist": min_d[0], "min_pair": min_d[1],
       "sim_elapsed": rospy.get_time() - t0, "wall_elapsed": time.time() - wall0}
for n in names:
    st, tt = res.get(n, (None, None))
    gx = goal_xy.get(n)
    dg = math.hypot(pose[n][0] - gx[0], pose[n][1] - gx[1]) if gx else None
    out["robots"][n] = {"status": st, "time": tt, "path": path[n], "dist_to_goal": dg,
                        "stall_msgs": stalled[n]}
json.dump(out, open(OUT, "w"), indent=1)
print("[monitor] done", flush=True)
