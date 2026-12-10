#!/usr/bin/env python3
import glob, json, os, statistics, sys
out = sys.argv[1]; modes = sys.argv[2:]; ok_all = True
for m in modes:
    f = os.path.join(out, "result_%s.json" % m)
    if not os.path.exists(f): print("[demo] %s: no result" % m); ok_all = False; continue
    r = json.load(open(f)); rb = r["robots"]
    print("\n[demo] ---- mode %s (sim %.1fs, wall %.1fs) ----" % (m, r["sim_elapsed"], r.get("wall_elapsed", 0)))
    print("[demo] %-8s %-9s %8s %8s %9s %6s" % ("robot", "status", "time[s]", "path[m]", "d_goal[m]", "stall"))
    names = {3: "SUCCEEDED", 4: "ABORTED", 2: "PREEMPTED", None: "TIMEOUT"}
    for n, v in sorted(rb.items()):
        print("[demo] %-8s %-9s %8s %8.2f %9s %6d" % (n, names.get(v["status"], v["status"]),
              "%.1f" % v["time"] if v["time"] else "-", v["path"],
              "%.2f" % v["dist_to_goal"] if v["dist_to_goal"] is not None else "-", v["stall_msgs"]))
    succ = sum(v["status"] == 3 for v in rb.values())
    coll = sum(v["stall_msgs"] > 0 for v in rb.values())
    times = [v["time"] for v in rb.values() if v["status"] == 3]
    paths = [v["path"] for v in rb.values() if v["status"] == 3]
    ms = []
    for tf in glob.glob(os.path.join(out, "timing_%s" % m, "*.txt")):
        ms += [float(x) for x in open(tf) if x.strip()]
    ms.sort()
    print("[demo] %s: goals reached %d/%d, robots with stall(contact) %d, min inter-robot centre dist %.2f m %s"
          % (m, succ, len(rb), coll, r["min_inter_robot_dist"], r["min_pair"]))
    if times:
        print("[demo] %s: travel time mean %.1f s max %.1f s (makespan); path length mean %.2f m total %.2f m"
              % (m, statistics.mean(times), max(times), statistics.mean(paths), sum(paths)))
    if ms:
        print("[demo] %s: TEB cycle (computeVelocityCommands) wall time: n=%d mean %.1f ms median %.1f ms p95 %.1f ms max %.1f ms"
              % (m, len(ms), statistics.mean(ms), ms[len(ms)//2], ms[int(0.95*len(ms))], ms[-1]))
    if m == modes[0]:
        ok_all = ok_all and succ == len(rb) and coll == 0
print("\n[demo] RESULT: %s (criterion: all goals reached, no Stage stall, in mode %s)" % ("PASS" if ok_all else "FAIL", modes[0]))
sys.exit(0 if ok_all else 1)
