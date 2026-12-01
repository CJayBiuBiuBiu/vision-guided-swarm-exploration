"""Replay entrance probe starts and check that probes never overlap."""

from collections import Counter, defaultdict
import math

from audit_waypoint_visibility import audit_waypoints, equal_point
from run_policy_goal_retention import SHIELD_CLEARANCE


def audit_probes(run, events, directory):
    from exploration_coordinator import GRID_RES, astar_grid
    from opening_probe import MAX_ROUTE_M, Opening, PROBE_TIMEOUT_S, STALL_S, openings, probe_route
    from passage_information import restore_map

    def require(condition, message):
        if not condition:
            raise ValueError(f"{message} in {directory}")

    mode = run["opening_probe_mode"]
    require(events[0]["opening_probe_mode"] == mode, "Opening probe mode differs")
    followup = mode == "wait_retry"
    max_route = MAX_ROUTE_M
    timeout = PROBE_TIMEOUT_S
    if followup:
        from opening_probe import RETRY_MAX_ROUTE_M, RETRY_TIMEOUT_S, WAIT_CANCELS, WAIT_WINDOW_S

        max_route, timeout = RETRY_MAX_ROUTE_M, RETRY_TIMEOUT_S
    assignments = {}
    active = None
    outcomes = Counter()
    checks = Counter()
    triggers = Counter()
    cancellations = defaultdict(list)
    start_times = []
    for event in events:
        kind = event["event"]
        if kind == "outcome" and event["outcome"] == "wait":
            cancellations[event["robot"]].append(event["elapsed_sim_s"])
        elif kind == "opening_probe_check":
            require(followup and event["reason"] in {"clearance", "no_route", "no_opening"},
                    "Unexpected opening check")
            checks[event["reason"]] += 1
        elif kind == "assigned" and event["selection_source"] == "opening_probe":
            require(mode != "off", "Probe assigned in the control arm")
            assignments[event["selected_frontier_id"]] = event
        elif kind == "opening_probe_start":
            require(mode != "off" and active is None, "Unexpected or overlapping probe")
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
            reason = event.get("trigger", "team_stall")
            if reason == "wait_retry" and followup:
                stamps = event["wait_cancellation_stamps"]
                elapsed = event["elapsed_sim_s"]
                recent = [t for t in cancellations[event["robot"]] if 0 <= elapsed - t <= WAIT_WINDOW_S + 0.25]
                require(len(stamps) == WAIT_CANCELS and stamps == sorted(stamps)
                        and 0 <= event["control_stamp"] - stamps[-1]
                        <= event["control_stamp"] - stamps[0] <= WAIT_WINDOW_S
                        and len(recent) >= WAIT_CANCELS, "Retry lacks three recent WAIT cancellations")
            else:
                require(reason == "team_stall" and event["stall_s"] >= STALL_S,
                        "Probe start lacks team stall evidence")
            triggers[reason] += 1
            require(event["clearance_m"] > SHIELD_CLEARANCE
                    and opening in openings(grid, start, GRID_RES, max_route), "Probe start lacks map evidence")
            grid = grid.copy()
            grid[start[1], start[0]] = 1
            require(probe_route(grid, start, opening, astar_grid, GRID_RES, max_route) is not None,
                    "Probe start lacks a safe approach")
            start_times.append(event["elapsed_sim_s"])
        elif kind == "opening_probe_end":
            require(active is not None and event["frontier_id"] == active["frontier_id"]
                    and event["robot"] == active["robot"], "Probe end has no matching start")
            age = event["control_stamp"] - active["control_stamp"]
            reason = event["reason"]
            require(math.isfinite(age) and 0 <= age <= timeout + 1
                    and reason in {"reached", "timeout", "clearance", "no_progress", "blocked", "invalidated"},
                    "Probe end has invalid timing or reason")
            outcomes[reason] += 1
            active = None
    require(not assignments, "Opening probe assignment has no start evidence")
    if active is not None:
        require(events[-1]["elapsed_sim_s"] - active["elapsed_sim_s"] <= timeout + 1,
                "Probe continued beyond its timeout")
    waypoints = audit_waypoints(dict(run, waypoint_visibility_mode="corner_safe"), events, directory)
    execution = {key: int(waypoints[key]) for key in ("probe_waypoints", "probe_waypoints_within_near_range")
                 if key in waypoints}
    return dict(opening_probe_starts=len(start_times),
                first_opening_probe_s=min(start_times, default=None),
                opening_probe_reached=outcomes["reached"],
                opening_probe_timeout=outcomes["timeout"],
                opening_probe_clearance=outcomes["clearance"],
                opening_probe_no_progress=outcomes["no_progress"],
                opening_probe_blocked=outcomes["blocked"],
                opening_probe_invalidated=outcomes["invalidated"],
                opening_probe_active_at_end=int(active is not None),
                opening_probe_team_stall_starts=triggers["team_stall"],
                opening_probe_wait_retry_starts=triggers["wait_retry"],
                opening_probe_checks_clearance=checks["clearance"],
                opening_probe_checks_no_route=checks["no_route"],
                opening_probe_checks_no_opening=checks["no_opening"],
                audited_waypoints=waypoints["published_waypoints"],
                audited_blocked_waypoints=waypoints["published_blocked_waypoints"], **execution)
