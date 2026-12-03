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
    fixture_events = [event for event in events if event["event"] == "region_fixture_start"]
    fixture = {}
    if "region_fixture_gate_y" in run:
        if len(fixture_events) != 1 or events[0]["region_fixture_gate_y"] != run["region_fixture_gate_y"]:
            raise ValueError(f"Missing fixture start or gate in {directory}")
        start, = fixture_events
        marker = events.index(start)
        if (start["robot"] != "robot1" or start["gate_xy"][1] != run["region_fixture_gate_y"]
                or any(event["event"] == "assigned" for event in events[:marker])
                or any(math.dist(start["positions_xy"][f"robot{i}"], pose[:2]) > 0.08
                       for i, pose in enumerate(run["spawn_poses"], 1))):
            raise ValueError(f"Fixture did not start from the frozen poses in {directory}")
        start_s = start["elapsed_sim_s"]
        cutoff = start_s + 30
        samples = [(float(row["elapsed_sim_s"]), float(row["coverage_pct"])) for row in metrics]
        if start_s < 0 or cutoff > samples[-1][0]:
            raise ValueError(f"Post-crossing fixture lacks 30 scored seconds in {directory}")
        initial = start["coverage_pct"]
        fixture = dict(fixture_start_s=start_s, fixture_initial_coverage_pct=initial,
                       fixture_gain_30s_pp=max(coverage for t, coverage in samples if t <= cutoff) - initial,
                       fixture_final_gain_pp=samples[-1][1] - initial)
    elif fixture_events:
        raise ValueError(f"Unexpected fixture start in {directory}")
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
        if mode not in ("on", "fixture"):
            raise ValueError(f"Disabled region follow-up generated events in {directory}")
        now = event["control_stamp"]
        if kind == "region_followup_start":
            trigger = event["trigger"]
            if mode == "fixture":
                confirmed = (trigger == "fixture" and robot == start["robot"]
                             and now == start["control_stamp"] and event["gate_xy"] == start["gate_xy"]
                             and event["normal"] == [0, -1])
            else:
                evidence = {"probe": successful, "recovery": recovered}
                confirmed = (robot, now) in evidence.get(trigger, ())
            if (robot in active or not confirmed or not 0 < event["deadline"] - now <= WINDOW_S + 1e-6
                    or (event["gate_xy"] is not None) != (trigger in ("probe", "fixture"))):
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
    if mode == "fixture" and counts["region_fixture_windows"] != 1:
        raise ValueError(f"Expected exactly one region window in {directory}")
    result = {key: counts[key] for key in (
        "region_windows", "region_probe_windows", "region_recovery_windows", "region_goals",
        "region_goals_reached", "region_no_progress", "region_no_feasible_goal")}
    if fixture:
        fixture["region_fixture_windows"] = counts["region_fixture_windows"]
    return dict(**result, **fixture)
