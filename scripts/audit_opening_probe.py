"""Replay entrance probe starts and check that probes never overlap."""

from collections import Counter
import math

from audit_waypoint_visibility import audit_waypoints, equal_point
from run_policy_goal_retention import SHIELD_CLEARANCE


def audit_probes(run, events, directory):
    from exploration_coordinator import GRID_RES, astar_grid
    from opening_probe import Opening, PROBE_TIMEOUT_S, STALL_S, openings, probe_route
    from passage_information import restore_map

    def require(condition, message):
        if not condition:
            raise ValueError(f"{message} in {directory}")

    mode = run["opening_probe_mode"]
    require(events[0]["opening_probe_mode"] == mode, "Opening probe mode differs")
    assignments = {}
    active = None
    outcomes = Counter()
    start_times = []
    for event in events:
        kind = event["event"]
        if kind == "assigned" and event["selection_source"] == "opening_probe":
            require(mode == "stalled", "Probe assigned in the control arm")
            assignments[event["selected_frontier_id"]] = event
        elif kind == "opening_probe_start":
            require(mode == "stalled" and active is None, "Unexpected or overlapping probe")
            active = event
            assignment = assignments.pop(event["frontier_id"], None)
            grid, xs, ys = restore_map(event["map"])
            start = tuple(event["origin_cell"])
            opening = Opening(tuple(event["gate"]), tuple(event["normal"]),
                              tuple(tuple(cell) for cell in event["stem"]))
            ix, iy = opening.stem[-1]
            require(assignment is not None and assignment["robot"] == event["robot"]
                    and equal_point(assignment["selected_xy"], (xs[ix], ys[iy])),
                    "Probe target disagrees with its assignment")
            require(event["stall_s"] >= STALL_S and event["clearance_m"] > SHIELD_CLEARANCE
                    and opening in openings(grid, start, GRID_RES), "Probe start lacks map or stall evidence")
            grid[start[1], start[0]] = 1
            require(probe_route(grid, start, opening, astar_grid, GRID_RES) is not None,
                    "Probe start lacks a safe approach")
            start_times.append(event["elapsed_sim_s"])
        elif kind == "opening_probe_end":
            require(active is not None and event["frontier_id"] == active["frontier_id"]
                    and event["robot"] == active["robot"], "Probe end has no matching start")
            age = event["control_stamp"] - active["control_stamp"]
            reason = event["reason"]
            require(math.isfinite(age) and 0 <= age <= PROBE_TIMEOUT_S + 1
                    and reason in {"reached", "timeout", "clearance", "no_progress", "blocked", "invalidated"},
                    "Probe end has invalid timing or reason")
            outcomes[reason] += 1
            active = None
    require(not assignments, "Opening probe assignment has no start evidence")
    if active is not None:
        require(events[-1]["elapsed_sim_s"] - active["elapsed_sim_s"] <= PROBE_TIMEOUT_S + 1,
                "Probe continued beyond its timeout")
    waypoints = audit_waypoints(dict(run, waypoint_visibility_mode="corner_safe"), events, directory)
    return dict(opening_probe_starts=len(start_times),
                first_opening_probe_s=min(start_times, default=None),
                opening_probe_reached=outcomes["reached"],
                opening_probe_timeout=outcomes["timeout"],
                opening_probe_clearance=outcomes["clearance"],
                opening_probe_no_progress=outcomes["no_progress"],
                opening_probe_blocked=outcomes["blocked"],
                opening_probe_invalidated=outcomes["invalidated"],
                opening_probe_active_at_end=int(active is not None),
                audited_waypoints=waypoints["published_waypoints"],
                audited_blocked_waypoints=waypoints["published_blocked_waypoints"])
