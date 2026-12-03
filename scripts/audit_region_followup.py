"""Audit the event sequence and bounded goals of region follow-up."""

from collections import Counter
import math


def audit_region_followup(run, events, metrics, directory):
    from motion_safety import recovery_succeeded
    from passage_information import MIN_GAIN_CELLS
    from region_followup import MAX_GOALS, OVERLAP_RADIUS_M, WINDOW_S, RegionFollowup

    thresholds = {float(row["recovery_success_distance_m"]) for row in metrics}
    if len(thresholds) != 1:
        raise ValueError(f"Recovery threshold changed in {directory}")
    minimum_distance, = thresholds
    recovery_succeeded(0.0, minimum_distance)
    mode = run["region_followup_mode"]
    if events[0]["region_followup_mode"] != mode:
        raise ValueError(f"Region follow-up mode differs in {directory}")
    successful = {(event["robot"], event["control_stamp"])
                  for event in events if event["event"] == "opening_probe_end"
                  and event["reason"] == "reached"}
    recovered = {(event["robot"], event["control_stamp"])
                 for event in events if event["event"] == "route_recovery_resume"
                 and recovery_succeeded(event["displacement_m"], minimum_distance)}
    counts = Counter()
    active, attempts = {}, {}
    for event in events:
        kind, robot = event["event"], event.get("robot")
        if kind == "assigned" and event["selection_source"] == "region_followup":
            attempts[event["attempt_id"]] = event["selected_frontier_id"]
        if kind == "outcome" and event["attempt_id"] in attempts:
            attempts.pop(event["attempt_id"])
            counts["region_goals_reached"] += event["outcome"] == "reached"
            counts["region_goal_outcomes"] += 1
        if not kind.startswith("region_followup_"):
            continue
        if mode != "on":
            raise ValueError(f"Disabled region follow-up generated events in {directory}")
        now = event["control_stamp"]
        if kind == "region_followup_start":
            trigger = event["trigger"]
            evidence = successful if trigger == "probe" else recovered
            if (robot in active or (robot, now) not in evidence or trigger not in ("probe", "recovery")
                    or not 0 < event["deadline"] - now <= WINDOW_S + 1e-6
                    or (event["gate_xy"] is not None) != (trigger == "probe")):
                raise ValueError(f"Invalid region follow-up trigger in {directory}")
            active[robot] = RegionFollowup(event["origin_xy"], event["deadline"], trigger,
                                          event["gate_xy"], event["normal"])
            counts["region_windows"] += 1
            counts[f"region_{trigger}_windows"] += 1
        elif kind == "region_followup_goal":
            state = active[robot]
            target = event["target_xy"]
            if (not state.contains(target) or len(state.tried) >= MAX_GOALS
                    or not 0 < event["expected_travel_s"] <= state.deadline - now + 1e-6
                    or event["gain_cells"] < MIN_GAIN_CELLS or event["path_m"] <= 0
                    or any(math.dist(target, peer) < OVERLAP_RADIUS_M for peer in event["other_goals"])
                    or event["frontier_id"] not in attempts.values()):
                raise ValueError(f"Invalid region follow-up goal in {directory}")
            state.tried.append(target)
            counts["region_goals"] += 1
        elif kind == "region_followup_end":
            if len(active.pop(robot).tried) != event["goals"]:
                raise ValueError(f"Region trace disagrees on number of goals in {directory}")
            counts["region_no_progress"] += event["reason"] == "region_no_progress"
            counts["region_no_feasible_goal"] += event["reason"] == "region_no_feasible_goal"
    if attempts or counts["region_goals"] != counts["region_goal_outcomes"]:
        raise ValueError(f"Region goal trace is incomplete in {directory}")
    return {key: counts[key] for key in (
        "region_windows", "region_probe_windows", "region_recovery_windows", "region_goals",
        "region_goals_reached", "region_no_progress", "region_no_feasible_goal")}
