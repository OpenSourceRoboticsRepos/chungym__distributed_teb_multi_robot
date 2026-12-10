#!/usr/bin/env python3
"""Instrument teb_local_planner_ros.cpp: log the wall time of each computeVelocityCommands() call."""
import sys
p = sys.argv[1]
s = open(p).read()
anchor = "  static uint32_t seq = 0;\n  cmd_vel.header.seq = seq++;"
assert anchor in s, "anchor not found"
timer = r'''  struct TebCycleTimer {
    ros::WallTime t0;
    TebCycleTimer() : t0(ros::WallTime::now()) {}
    ~TebCycleTimer() {
      static std::ofstream f;
      if (!f.is_open()) {
        std::string ns = ros::this_node::getNamespace();
        for (auto& c : ns) if (c == '/') c = '_';
        f.open("/tmp/teb_timing/" + ns + ".txt", std::ios::app);
      }
      f << (ros::WallTime::now() - t0).toSec() * 1000.0 << "\n";
      f.flush();
    }
  } teb_cycle_timer__;
'''
s = s.replace(anchor, timer + anchor, 1)
s = "#include <fstream>\n" + s
open(p, "w").write(s)
print("patched", p)
