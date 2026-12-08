"""Tests for sysinfo.py using a fake /sys and /proc built from real Ventuno Q output (Dec 8).
Run: python3 test_sysinfo.py"""
import os
import tempfile
from sysinfo import SysMonitor

fails = 0


def check(cond, msg):
    global fails
    print(("ok:   " if cond else "FAIL: ") + msg)
    if not cond:
        fails += 1


ZONES = """aoss-2-thermal 28500
cpu-1-0-0-thermal 28800
pmm8620au_0_sail_xo 31740
nsp-0-0-1-thermal 28000
nsp-0-1-1-thermal 27600
cpu-0-0-0-thermal 29300
pmm8650au_1_sdram 32272
gpuss-0-thermal 28200
gpuss-1-thermal 28500
ddrss-0-thermal 28500
ddrss-1-thermal 28300
cpuss-0-0-thermal 29000
cpu-1-2-0-thermal 29200
camss-0-thermal 28200"""

root = tempfile.mkdtemp()
for i, line in enumerate(ZONES.splitlines()):
    t, v = line.split()
    d = os.path.join(root, "sys/class/thermal/thermal_zone%d" % i)
    os.makedirs(d)
    open(os.path.join(d, "type"), "w").write(t + "\n")
    open(os.path.join(d, "temp"), "w").write(v + "\n")
os.makedirs(os.path.join(root, "proc/net"))
open(os.path.join(root, "proc/net/wireless"), "w").write(
    "Inter-| sta-|   Quality        |   Discarded packets               | Missed | WE\n"
    " face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22\n"
    "wlp3s0: 0000   65.  -45.  -256        0      0      0      0      0        0\n")
open(os.path.join(root, "proc/meminfo"), "w").write(
    "MemTotal:       15652000 kB\nMemFree:        12000000 kB\nMemAvailable:   14509000 kB\n")
open(os.path.join(root, "proc/uptime"), "w").write("3723.51 20000.00\n")
open(os.path.join(root, "proc/loadavg"), "w").write("0.42 0.31 0.20 1/400 1234\n")
stat1 = "cpu  100 0 100 800 0 0 0 0 0 0\ncpu0 50 0 50 400 0 0 0 0 0 0\ncpu1 50 0 50 400 0 0 0 0 0 0\n"
stat2 = "cpu  300 0 100 1000 0 0 0 0 0 0\ncpu0 250 0 50 400 0 0 0 0 0 0\ncpu1 50 0 50 600 0 0 0 0 0 0\n"
open(os.path.join(root, "proc/stat"), "w").write(stat1)

m = SysMonitor(root)
t = m.temps()
check(t == {"cpu": 29.3, "gpu": 28.5, "npu": 28.0, "mem": 28.5}, "temps grouped, hottest per group: %s" % t)
s1 = m.snapshot({"stm": 0, "loop": 0}, now=10.0)
check(s1["cpu"]["total"] is None, "first CPU sample has no rate yet")
open(os.path.join(root, "proc/stat"), "w").write(stat2)
s2 = m.snapshot({"stm": 10, "loop": 20}, now=11.0)
check(s2["cpu"]["total"] == 50.0 and s2["cpu"]["cores"] == [100.0, 0.0], "CPU busy %%: %s" % s2["cpu"])
check(s2["rates"] == {"stm": 10.0, "loop": 20.0}, "message rates: %s" % s2["rates"])
check(s2["wifi"] == {"iface": "wlp3s0", "quality": 65.0, "signal_dbm": -45.0}, "wifi parsed: %s" % s2["wifi"])
check(s2["mem"]["total_gb"] == 14.93 and 1.0 < s2["mem"]["used_gb"] < 1.2, "memory: %s" % s2["mem"])
check(s2["uptime_s"] == 3723 and s2["cpu"]["load"] == [0.42, 0.31, 0.2], "uptime and load")
check(s2["disk"] is not None and s2["disk"]["total_gb"] > 0, "disk usage")
check(m.snapshot(now=11.5) is s2, "cached within 0.8 s")

empty = SysMonitor(tempfile.mkdtemp())
e = empty.snapshot({"stm": 0, "loop": 0}, now=1.0)
check(e["temps"]["cpu"] is None and e["wifi"] is None and e["mem"] is None, "missing files -> None, no crash")

real = SysMonitor().snapshot()
check(isinstance(real, dict), "runs against this machine's real /proc without errors")

print("\n%d FAILED" % fails if fails else "\nALL PASSED")
raise SystemExit(1 if fails else 0)
