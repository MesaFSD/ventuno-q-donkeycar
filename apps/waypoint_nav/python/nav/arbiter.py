"""Combine the path command with obstacle avoidance. Safety first.

`avoid` is the output of drive_fsd's Avoider.update(): (steer_pct, thr_pct, reason) or None.
Its reason starts with "STOP", "AVOID" or "CLEAR" (may have " +wall left/right" added).
`zones` is the (left, center, right) nearest distances in meters that fed the avoider, or None.

Rules, in order:
  1. require_avoid and no avoid data            -> STOP
  2. avoid says STOP                             -> STOP
  3. avoid says AVOID                            -> avoid's steering, the lower of the two throttles
  4. clear (or no avoid in use)                  -> path steering, the lower of the two throttles, plus:
     a. side guard: path steering may not turn toward a side closer than side_guard_m
     b. hold: (passed in by Mission) after an avoid, don't turn back toward the obstacle's side yet
     c. if the avoider reports "+wall", its side push is ADDED to the path steering
The STM32 still has the final say after this.
"""
from typing import Optional, Tuple

from .types import Command

AvoidOut = Optional[Tuple[int, int, str]]
Zones = Optional[Tuple[float, float, float]]


def arbitrate(path_cmd: Command, avoid: AvoidOut, require_avoid: bool,
              zones: Zones = None, side_guard_m: float = 0.0, hold_dir: int = 0) -> Command:
    """hold_dir: +1 = we avoided to the RIGHT (obstacle on the left): block left turns.
                 -1 = we avoided to the LEFT: block right turns. 0 = no hold."""
    if avoid is None:
        if require_avoid:
            return Command.stop("STOP: no obstacle data")
        return path_cmd
    a_steer, a_thr, a_reason = avoid
    if a_reason.startswith("STOP"):
        return Command.stop(a_reason)
    thr = min(path_cmd.thr_pct, max(0, a_thr))
    if a_reason.startswith("AVOID"):
        return Command(int(a_steer), thr, a_reason + " (path paused)")

    steer = path_cmd.steer_pct
    notes = []
    if zones is not None and side_guard_m > 0:
        left, _, right = zones
        if left is not None and 0 < left < side_guard_m and steer < 0:
            steer = 0
            notes.append("guard L")
        if right is not None and 0 < right < side_guard_m and steer > 0:
            steer = 0
            notes.append("guard R")
    if (hold_dir > 0 and steer < 0) or (hold_dir < 0 and steer > 0):
        steer = 0
        notes.append("hold")
    if "+wall" in a_reason:
        steer += int(a_steer)
        notes.append(a_reason[a_reason.index("+wall"):])
    steer = max(-100, min(100, steer))
    return Command(steer, thr, " ".join([path_cmd.reason] + notes))
