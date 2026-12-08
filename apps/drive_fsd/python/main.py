"""Linux side of drive_fsd (runs in App Lab next to the STM32 sketch).

Sends steering/throttle to the STM32 over the Bridge ("auto_cmd") 20 times a second.
The STM32 only uses these when it is ARMED and the mode switch is on AUTO,
and goes to neutral by itself if they stop for 200 ms.

MODE (pick one):
  "sweep"       bench test, no camera: slow steering sweep + small throttle, and every
                10 s it goes silent for 1 s to show the STM32 timeout working.
  "avoid_fake"  bench test, no camera: avoidance driven by a scripted fake scene.
  "avoid_oak"   real: avoidance driven by the OAK-D-LR depth camera.
"""
import math
import os
import time

from arduino.app_utils import App, Bridge
from arduino.app_bricks.web_ui import WebUI

from avoid import Avoider
from depth_zones import FakeDepth
from sysinfo import SysMonitor

MODE = "sweep"        # "sweep" | "avoid_fake" | "avoid_oak"
SEND_HZ = 20
PRINT_EVERY_S = 0.5

STATE = {0: "BOOT", 1: "DISARMED", 2: "ARMED"}
SOURCE = {0: "-", 1: "MANUAL", 2: "AUTO", 3: "AUTO-NO-CMD"}
status = {"text": "no status from STM32 yet"}
stm = {"t": None}                  # latest STM32 status (for the dashboard)
linux = {"steer": None, "thr": None, "note": "", "sending": False}
kill = {"latched": False, "since": None}
counts = {"stm": 0, "loop": 0}             # totals, turned into Hz for the System tab
sysmon = SysMonitor()   # dashboard kill request (the STM32 latches its own copy)


def drive_status(state, source, link_ok, steer_us, esc_us,
                 mode_auto=False, arm_high=False, stick_steer=0, stick_thr=0, killed=False):
    # Runs in the Bridge thread: only store, no Bridge calls here.
    counts["stm"] += 1
    stm.update(t=time.monotonic(), state=STATE.get(state, str(state)), source=SOURCE.get(source, str(source)),
               link=bool(link_ok), steer_us=steer_us, esc_us=esc_us, mode_auto=bool(mode_auto),
               arm_high=bool(arm_high), stick_steer=stick_steer, stick_thr=stick_thr, killed=bool(killed))
    status["text"] = "%s src=%s link=%s servo_us=%d esc_us=%d" % (
        stm["state"], stm["source"], "OK" if link_ok else "LOST", steer_us, esc_us)


Bridge.provide("drive_status", drive_status)

# ---- Dashboard (display only; all safety stays on the STM32) ----
HERE = os.path.dirname(os.path.abspath(__file__))
UI_DIR = "/app/assets" if os.path.exists("/app/assets/index.html") else HERE   # index.html in python/ works too
web_ui = WebUI(assets_dir_path=UI_DIR)


def api_status():
    now = time.monotonic()
    age = None if stm["t"] is None else round(now - stm["t"], 2)
    s = {k: v for k, v in stm.items() if k != "t"}
    return {
        "uptime": round(now - t0, 1),
        "stm_age": age,                      # seconds since the STM32 last reported
        "stm": s,
        "linux": dict(linux, mode=MODE,
                      zones=list(last_zones) if MODE != "sweep" else None),
        "kill": {"requested": kill["latched"],
                 "for_s": None if kill["since"] is None else round(now - kill["since"], 1)},
    }


def api_kill():
    # Send right away (not waiting for the loop), then the loop repeats it every tick.
    kill["latched"] = True
    kill["since"] = time.monotonic()
    Bridge.notify("kill")
    print("KILL pressed on dashboard")
    return {"ok": True}


def api_kill_release():
    # Only stops asking for kill. The STM32 stays killed until the arm switch goes low.
    kill["latched"] = False
    kill["since"] = None
    print("Kill released on dashboard (STM32 still needs arm switch low)")
    return {"ok": True}


def api_system():
    snap = dict(sysmon.snapshot(dict(counts)))
    snap["stm_age"] = None if stm["t"] is None else round(time.monotonic() - stm["t"], 2)
    return snap


web_ui.expose_api("GET", "/api/status", api_status)
web_ui.expose_api("GET", "/api/system", api_system)
web_ui.expose_api("POST", "/api/kill", api_kill)
web_ui.expose_api("POST", "/api/kill_release", api_kill_release)

t0 = time.monotonic()
last_print = 0.0
avoider = Avoider()
depth = None
if MODE == "avoid_fake":
    depth = FakeDepth()
elif MODE == "avoid_oak":
    from depth_zones import OakDepth
    depth = OakDepth()
last_zones = (None, None, None)


def send(steer, thr):
    Bridge.notify("auto_cmd", int(steer), int(thr))


def loop():
    global last_print, last_zones
    t = time.monotonic() - t0
    note = ""
    counts["loop"] += 1

    if MODE == "sweep":
        if t % 10.0 >= 9.0:
            note = "SILENT (STM32 should time out)"
            steer = thr = None
        else:
            steer = round(60 * math.sin(t * 0.8))
            thr = 10
    else:
        z = depth.get()   # None = no new camera frame this time
        if z is not None:
            last_zones = z[:3]
            steer, thr, note = avoider.update(*last_zones, now=time.monotonic())
        else:
            # Do not re-feed old values: that would hide a dead camera. The avoider
            # bridges short gaps itself and stops after 0.3 s without new data.
            steer, thr, note = avoider.update(None, None, None, now=time.monotonic())

    if kill["latched"]:
        Bridge.notify("kill")          # keep repeating so one lost message cannot undo it
        steer, thr, note = 0, 0, "KILLED from dashboard"
    if steer is not None:
        send(steer, thr)
    linux.update(steer=steer, thr=thr, note=note, sending=steer is not None)

    if t - last_print >= PRINT_EVERY_S:
        last_print = t
        z = " ".join("-" if v is None else "%.1f" % v for v in last_zones) if MODE != "sweep" else ""
        print("[%6.1f] cmd steer=%s thr=%s %s %s | STM32: %s" % (
            t, steer, thr, ("zones=" + z) if z else "", note, status["text"]))

    time.sleep(1.0 / SEND_HZ)


App.run(user_loop=loop)
