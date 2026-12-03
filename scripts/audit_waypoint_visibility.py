"""Replay commanded lookahead points and the scan maps used to check them."""

import numpy as np

from run_dynamic_passage_study import ARENA


def equal_point(recorded, reconstructed):
    if recorded is None or reconstructed is None:
        return recorded is None and reconstructed is None
    return np.allclose(recorded, reconstructed, rtol=0, atol=1e-7)


def audit_waypoints(run, events, directory):
    from exploration_coordinator import GRID_RES, MAX_WAYPOINT_DIST, waypoint_along_path
    from passage_information import restore_map
    from waypoint_visibility import visible_lookahead, waypoint_ray_blocked

    mode = run["waypoint_visibility_mode"]
    corner_safe = mode == "corner_safe"
    corner_options = {"avoid_occupied_corners": True} if corner_safe else {}
    if run.get("corner_path_study"):
        from waypoint_visibility import occupied_corner

    def require(ok, message):
        if not ok:
            raise ValueError(f"{message} in {directory}")

    require(events[0]["waypoint_visibility_mode"] == mode, "Waypoint mode differs")
    counts = dict(waypoint_checks=0, requested_blocked_waypoints=0, published_waypoints=0,
                  published_blocked_waypoints=0, shortened_waypoints=0, withheld_waypoints=0)
    probe_limit = run.get("opening_probe_lookahead_m")
    probes = {(e["robot"], e["frontier_id"]) for e in events if e["event"] == "opening_probe_start"}
    if probe_limit is not None:
        from near_goal_tracking import NEAR_GOAL_RANGE_M

        require(events[0]["opening_probe_lookahead_m"] == probe_limit, "Opening lookahead differs")
        counts.update(probe_waypoints=0, probe_waypoints_within_near_range=0)
    if run.get("corner_path_study"):
        counts.update(path_snapshots_with_occupied_corner=0, published_corner_crossings=0)
    region_goals = {}
    for event in events:
        kind = event["event"]
        robot = event.get("robot")
        if run.get("region_followup_mode") in ("on", "fixture"):
            if kind == "assigned" and event["selection_source"] == "region_followup":
                region_goals[robot] = event["selected_frontier_id"]
            elif kind == "outcome":
                region_goals.pop(robot, None)
        if kind != "waypoint_visibility":
            continue
        grid, xs, ys = restore_map(event["map"])
        require(abs(event["map"]["resolution"] - GRID_RES) < 1e-7
                and np.allclose([xs[0], ys[0]], [ARENA[0] + GRID_RES / 2, ARENA[1] + GRID_RES / 2]),
                "Waypoint trace does not match the scan-map geometry")

        def cell(x, y):
            return (int(np.clip((x - ARENA[0]) / GRID_RES, 0, len(xs) - 1)),
                    int(np.clip((y - ARENA[1]) / GRID_RES, 0, len(ys) - 1)))

        pos = np.asarray(event["origin_xy"])
        path = event["path_xy"]
        on_probe = (event["robot"], event.get("frontier_id")) in probes
        on_region = robot in region_goals and region_goals[robot] == event.get("frontier_id")
        lookahead = (probe_limit if probe_limit is not None and (on_probe or on_region)
                     else MAX_WAYPOINT_DIST)
        require(event.get("lookahead_m", MAX_WAYPOINT_DIST) == lookahead, "Waypoint lookahead differs")
        if path:
            requested = waypoint_along_path(path, pos, lookahead)
        else:
            vector = np.asarray(event["target_xy"]) - pos
            requested = pos + vector * min(1.0, lookahead / max(np.linalg.norm(vector), 1e-9))
        visible = visible_lookahead(grid, pos, path, requested, cell, lookahead, **corner_options)
        issued = event["published_xy"]
        require(equal_point(event["requested_xy"], requested)
                and equal_point(event["candidate_xy"], visible)
                and equal_point(issued, requested if mode == "observe" else visible),
                "Published navigation point differs from replay")
        start = cell(*pos)
        counts["waypoint_checks"] += 1
        counts["requested_blocked_waypoints"] += waypoint_ray_blocked(grid, start, cell(*requested), **corner_options)
        if run.get("corner_path_study") and path:
            cells = [cell(*point) for point in path]
            counts["path_snapshots_with_occupied_corner"] += any(
                occupied_corner(grid, before, after) for before, after in zip(cells, cells[1:]))
        if issued is None:
            counts["withheld_waypoints"] += 1
            continue
        blocked = waypoint_ray_blocked(grid, start, cell(*issued), **corner_options)
        require(not blocked or mode == "observe", "Issued waypoint crosses occupied cells")
        counts["published_waypoints"] += 1
        counts["published_blocked_waypoints"] += blocked
        if probe_limit is not None and on_probe:
            counts["probe_waypoints"] += 1
            counts["probe_waypoints_within_near_range"] += np.linalg.norm(np.asarray(issued) - pos) <= NEAR_GOAL_RANGE_M
        if run.get("corner_path_study"):
            end = cell(*issued)
            counts["published_corner_crossings"] += (
                waypoint_ray_blocked(grid, start, end, avoid_occupied_corners=True)
                and not waypoint_ray_blocked(grid, start, end))
        counts["shortened_waypoints"] += not equal_point(issued, requested)
    require(counts["waypoint_checks"] > 0, "No navigation waypoints in trace")
    return counts
