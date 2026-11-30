"""Verify per-robot expiry and count goals that reached waypointing without A*."""

import math

from run_dynamic_passage_study import ARENA


def audit_unreachable_frontiers(run, events, directory):
    from exploration_coordinator import GRID_RES, NX, NY
    from route_recovery import UNREACHABLE_FRONTIER_COOLDOWN_S

    def cell(xy):
        return tuple(min(size - 1, max(0, int((value - lower) / GRID_RES)))
                     for value, lower, size in zip(xy, ARENA[:2], (NX, NY)))

    mode = run["unreachable_frontier_mode"]
    if events[0]["unreachable_frontier_mode"] != mode:
        raise ValueError(f"Unexpected frontier cooldown mode in {directory}")
    active = {}
    counts = dict(unreachable_selection_rejections=0, unreachable_replan_rejections=0,
                  pathless_waypoint_attempts=0, pathless_waypoints_issued=0)
    for event in events:
        kind = event["event"]
        if kind == "unreachable_frontier":
            reason = event["reason"]
            key = (event["robot"], cell(event["target_xy"]))
            start, end = event["control_stamp"], event["retry_after"]
            if (mode != "cooldown" or list(key[1]) != event["target_cell"]
                    or reason not in ("selection", "replan")
                    or start < active.get(key, -math.inf)
                    or not math.isclose(end - start, UNREACHABLE_FRONTIER_COOLDOWN_S, abs_tol=1e-6)):
                raise ValueError(f"Invalid frontier cooldown in {directory}")
            active[key] = end
            counts[f"unreachable_{reason}_rejections"] += 1
        elif kind == "assigned":
            key = (event["robot"], cell(event["selected_xy"]))
            if event["control_stamp"] < active.get(key, -math.inf):
                raise ValueError(f"Goal reassigned during its robot-local cooldown in {directory}")
        elif kind == "waypoint_visibility" and not event["path_xy"]:
            counts["pathless_waypoint_attempts"] += 1
            counts["pathless_waypoints_issued"] += event["published_xy"] is not None
    if mode == "cooldown" and counts["pathless_waypoint_attempts"]:
        raise ValueError(f"Pathless goal reached waypointing in {directory}")
    return counts
