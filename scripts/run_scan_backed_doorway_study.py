"""Re-evaluate scan-backed door selection before testing reserved paired maps."""

import argparse
from collections import Counter
import fcntl
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

from report_visual_door_pairs import passage_crossings
from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import ARENA, create_world, crossing_audit
from run_matched_vision_training import csv_rows, threshold_time, trial, write_csv
from run_policy_goal_retention import audit_decisions, read_json_lines
from run_revised_visual_lidar_pairs import pair_plan
from run_two_stage_doorway_validation import audit_stages
from run_visual_causal_study import DDPG_SHA
from run_wait_aligned_training import PLAN, recover_probe_attempt
from run_wait_margin_study import ROBOTS, audit_rechecks, node_log, verify_actions


SOURCE_TREE = "7fd16df9a62adff2c9ab8313e9b2b433ef2aa1aa"


def reserved_geometry(index):
    wall = (-0.74, 0.52, -0.06, 0.28, -0.45, 0.80)[index]
    left = (-2.01, -1.40, -2.10, -1.55, -2.19, -1.85)[index]
    right = (1.32, 2.18, 1.46, 2.04, 1.37, 1.91)[index]
    widths = ((0.94, 1.16), (1.22, 0.90), (0.88, 1.26),
              (1.23, 0.96), (1.17, 1.04), (0.98, 1.18))[index]
    openings = [[centre - width / 2, centre + width / 2]
                for centre, width in zip((left, right), widths)]
    edges = [ARENA[0], *(edge for gap in openings for edge in gap), ARENA[2]]
    obstacles = [[edges[i], wall - 0.10, edges[i + 1], wall + 0.10] for i in (0, 2, 4)]
    blocked = (1, 0, None, 1, None, 0)[index]
    if blocked is not None:
        lo, hi = openings[blocked]
        obstacles.append([lo - 0.04, wall - 0.88, hi + 0.04, wall - 0.72])
    return dict(arena=list(ARENA), wall_y=wall, openings=openings,
                obstacles=obstacles, blocked_exit=blocked, spawn_y=4.35,
                spawn_yaw=-math.pi / 2 + (index - 2.5) * 0.025)


def prove(results, directory):
    record = json.loads((directory / "experiment_manifest.json").read_text())
    if record["stage"] != "diagnostics" or record["source_tree"] != SOURCE_TREE:
        raise ValueError("The diagnostic stage must use the same deployed tree")
    for run in record["runs"]:
        seed = run["environment_seed"]
        marker = directory / f"eval_{run['seed']}_registered_{seed}.complete.json"
        item = json.loads(marker.read_text())
        if any(item["result"][key] != value for key, value in run.items()):
            raise ValueError("Diagnostic trial differs from its manifest")
        results.append(item["result"]["verified_visual_crossings"])
    if not any(results):
        raise ValueError("A visual doorway crossing has yet to pass the diagnostic gate")


def audit_exit_commands(events, geometry):
    from doorway_traversal import confirmed_exit_waypoint
    from exploration_coordinator import GRID_RES, Coordinator, configure_world
    from passage_information import restore_map
    from waypoint_visibility import passage_clearance_grid

    configure_world("passage_audit")
    planner = Coordinator.__new__(Coordinator)
    current, count = {}, 0
    for event in events:
        kind, robot = event["event"], event.get("robot")
        if kind == "door_attempt_start":
            current[robot] = dict(event)
        elif kind == "door_attempt_end":
            current.pop(robot)
        elif kind == "door_lane_recentred":
            from doorway_traversal import recenter_approach
            from exploration_coordinator import astar_grid

            record = current[robot]
            grid, _, _ = restore_map(event["map"])
            origin = np.asarray(event["xy"])
            xs = geometry["arena"][0] + (np.arange(grid.shape[1]) + 0.5) * GRID_RES
            ys = geometry["arena"][1] + (np.arange(grid.shape[0]) + 0.5) * GRID_RES
            padded = passage_clearance_grid(grid, planner._cell_index(*origin))
            expected = recenter_approach(
                grid, padded, xs, ys, origin, np.asarray(record["gate_xy"]), np.asarray(record["normal"]),
                planner._cell_index, astar_grid, GRID_RES,
                lambda target: np.allclose(target, event["exit_xy"], rtol=0, atol=1e-9))
            if (record.get("recentered") or event["goal_id"] != record["goal_id"]
                    or event["old_gate_xy"] != record["gate_xy"] or expected is None
                    or any(not np.allclose(value, event[key], rtol=0, atol=1e-9)
                           for value, key in zip(expected, ("gate_xy", "approach_xy", "exit_xy")))):
                raise ValueError("The changed doorway lane differs from the observed map")
            record.update(gate_xy=event["gate_xy"], exit_xy=event["exit_xy"], recentered=True)
        elif kind == "door_cross_waypoint":
            record = current[robot]
            if event["goal_id"] != record["goal_id"] or event["clearance_m"] <= 0.25:
                raise ValueError("A short exit command lacks active safe clearance")
            grid, _, _ = restore_map(event["map"])
            origin = np.asarray(event["origin_xy"])
            padded = passage_clearance_grid(grid, planner._cell_index(*origin))
            expected = confirmed_exit_waypoint(
                padded, planner._cell_index, origin, np.asarray(record["gate_xy"]),
                np.asarray(record["normal"]), np.asarray(record["exit_xy"]), GRID_RES)
            if "refined_scans" in event:
                from doorway_refinement import fine_exit_waypoint

                if expected is not None or not events[0].get("doorway_fine_clearance"):
                    raise ValueError("Fine clearance must follow a veto on the coarse path")
                expected = fine_exit_waypoint(
                    event["refined_scans"], origin, np.asarray(record["gate_xy"]),
                    np.asarray(record["normal"]), np.asarray(record["exit_xy"]),
                    GRID_RES, event["refined_at"])
            if expected is None or not np.allclose(expected, event["waypoint_xy"], rtol=0, atol=1e-9):
                raise ValueError("The short exit command differs from its observed scan prefix")
            count += 1
    return count


def audit_opportunity_starts(events, geometry):
    from active_passage import SCAN_MAX_EXTRA_ROUTE_M
    from doorway_traversal import find_door_opportunity
    from exploration_coordinator import GRID_RES, Coordinator, astar_grid, configure_world, route_length
    from opening_probe import MAX_ROUTE_M, WAIT_WINDOW_S
    from passage_information import restore_map

    configure_world("passage_audit")
    locate = Coordinator.__new__(Coordinator)._cell_index
    count = 0
    waited = {}
    for event in events:
        kind, robot = event["event"], event.get("robot")
        if kind == "policy_wait" and not event["keep"]:
            waited[robot] = event["elapsed_sim_s"]
        if kind != "door_attempt_start" or "opportunity" not in event:
            continue
        if not events[0].get("doorway_opportunities") or event["visual_redirect"]:
            raise ValueError("An unbound LiDAR opportunity cannot count as a visual redirect")
        grid, _, _ = restore_map(event["map"])
        xs = geometry["arena"][0] + (np.arange(grid.shape[1]) + 0.5) * GRID_RES
        ys = geometry["arena"][1] + (np.arange(grid.shape[0]) + 0.5) * GRID_RES
        pos = np.asarray(event["origin_xy"])
        start = locate(*pos)
        anchor = event["anchor_xy"]
        if event["opportunity"] == "idle":
            delay = event["elapsed_sim_s"] - waited.get(robot, -math.inf)
            if (anchor is not None or event["goal_id"] is not None
                    or not (event["team_exploration_stalled"] or 0 <= delay <= WAIT_WINDOW_S + .25)):
                raise ValueError("An idle opportunity lacks a recent wait or team stall")
            budget = MAX_ROUTE_M
        else:
            if anchor is None or event["goal_id"] is None:
                raise ValueError("An active opportunity lacks a frontier for cost comparison")
            path = astar_grid(grid, start, locate(*anchor), allow_unknown=False, avoid_occupied_corners=True)
            reason = "short_entry" if path else "disconnected_goal"
            if event["opportunity"] != reason:
                raise ValueError("The declared active opportunity differs from its frontier path")
            budget = route_length(path, GRID_RES) + SCAN_MAX_EXTRA_ROUTE_M if path else MAX_ROUTE_M
        gate = event["gate_xy"]
        exit_point = event["exit_xy"]
        direction = {"frontier": anchor} if events[0].get("doorway_forward_opportunities") else {}
        found = find_door_opportunity(
            grid, xs, ys, pos, start, locate, astar_grid,
            lambda g, target: np.allclose(g, gate, atol=1e-9, rtol=0)
            and np.allclose(target, exit_point, atol=1e-9, rtol=0), GRID_RES, budget,
            **direction)
        if found is None:
            raise ValueError("A selected opportunity lacks a known affordable approach")
        route, cost, gain = found
        if (not math.isclose(event["entry_budget_m"], budget, abs_tol=1e-9)
                or not math.isclose(event["entry_cost_m"], cost, abs_tol=1e-9)
                or event["opportunity_gain_cells"] != gain
                or any(not np.allclose(value, event[key], atol=1e-9, rtol=0) for value, key in zip(
                    route, ("gate_xy", "normal", "approach_xy", "exit_xy")))):
            raise ValueError("A selected opportunity differs from its scan evidence")
        count += 1
    return count


def audit_camera_previews(events, geometry, visual):
    from active_passage import SCAN_MAX_EXTRA_ROUTE_M, SCAN_MIN_TURN, SCAN_MAX_TURN, SCAN_TIMEOUT_S
    from doorway_traversal import find_door_opportunity
    from exploration_coordinator import GRID_RES, Coordinator, astar_grid, configure_world, route_length
    from opening_probe import MAX_ROUTE_M
    from passage_information import restore_map
    from waypoint_visibility import passage_clearance_grid

    configure_world("passage_audit")
    locate = Coordinator.__new__(Coordinator)._cell_index
    pending, transferred = None, False
    for event in events:
        if event["event"] == "door_preview_start":
            if not visual or pending is not None or event["clearance_m"] <= .25:
                raise ValueError("Unexpected or unsafe doorway preview")
            grid, _, _ = restore_map(event["map"])
            pos = np.asarray(event["origin_xy"])
            gate = np.asarray(event["gate_xy"])
            x, y = locate(*gate)
            start = locate(*pos)
            padded = passage_clearance_grid(grid, start)
            turn = math.atan2(*(gate - pos)[::-1]) - event["yaw"]
            turn = abs(math.atan2(math.sin(turn), math.cos(turn)))
            path = astar_grid(grid, start, locate(*event["anchor_xy"]),
                              allow_unknown=False, avoid_occupied_corners=True)
            budget = route_length(path, GRID_RES) + SCAN_MAX_EXTRA_ROUTE_M if path else MAX_ROUTE_M
            xs = geometry["arena"][0] + (np.arange(grid.shape[1]) + .5) * GRID_RES
            ys = geometry["arena"][1] + (np.arange(grid.shape[0]) + .5) * GRID_RES
            chosen = find_door_opportunity(
                grid, xs, ys, pos, start, locate, astar_grid,
                lambda candidate, _: math.dist(candidate, gate) < 1e-9, GRID_RES, budget,
                frontier=event["anchor_xy"], require_padded_gate=False)
            if (padded[y, x] == 1 or not SCAN_MIN_TURN <= turn <= SCAN_MAX_TURN
                    or chosen is None or not math.isclose(chosen[1], event["entry_cost_m"], abs_tol=1e-9)
                    or chosen[2] != event["potential_cells"]):
                raise ValueError("A camera preview lacks an affordable mapped approach")
            pending, transferred = event, False
        elif event["event"] == "door_attempt_start" and "preview_started" in event:
            if (pending is None or transferred or event["robot"] != pending["robot"]
                    or event["gate_xy"] != pending["gate_xy"] or not event["visual_redirect"]
                    or event["preview_started"] != pending["control_stamp"]
                    or not 0 <= event["control_stamp"] - event["preview_started"] < SCAN_TIMEOUT_S
                    or min(event["visual_evidence"]["image_stamps"]) < event["preview_started"]):
                raise ValueError("A preview redirect lacks a fresh, matching observation")
            transferred = True
        elif event["event"] == "door_preview_end":
            if (pending is None or event["robot"] != pending["robot"]
                    or event["gate_xy"] != pending["gate_xy"]
                    or transferred != (event["result"] == "redirected")):
                raise ValueError("Inconsistent doorway preview termination")
            pending = None


def audit_camera_steps(events, geometry, visual):
    from active_passage import MAX_IMAGE_AGE_S, PASSAGE_APPROACH_LOOKAHEAD_M
    from doorway_camera_leadin import distant_gain
    from doorway_traversal import known_ray
    from exploration_coordinator import GRID_RES, Coordinator, configure_world
    from passage_information import restore_map, useful_gain
    from waypoint_visibility import passage_clearance_grid

    configure_world("passage_audit")
    locate = Coordinator.__new__(Coordinator)._cell_index
    pending, last_door = None, None
    for event in events:
        if event["event"] == "door_camera_step_start":
            if not visual or pending is not None:
                raise ValueError("Unexpected or overlapping camera observation step")
            grid, _, _ = restore_map(event["map"])
            xs = geometry["arena"][0] + (np.arange(grid.shape[1]) + .5) * GRID_RES
            ys = geometry["arena"][1] + (np.arange(grid.shape[0]) + .5) * GRID_RES
            pos, target, anchor = (np.asarray(event[key]) for key in ("origin_xy", "waypoint_xy", "anchor_xy"))
            start, end = locate(*pos), locate(*target)
            evidence = event["evidence"]
            stamps = evidence["image_stamps"]
            radius = event["lidar_range_m"]
            gain = distant_gain(grid, xs, ys, pos, target, radius, evidence["score"])
            baseline = distant_gain(grid, xs, ys, pos, anchor, radius, evidence["baseline_score"])
            if (event["clearance_m"] <= .25 or start == end
                    or not math.isclose(math.dist(pos, target), PASSAGE_APPROACH_LOOKAHEAD_M, abs_tol=1e-9)
                    or not known_ray(passage_clearance_grid(grid, start), start, end)
                    or len(stamps) != 2 or stamps != sorted(set(stamps))
                    or any(not 0 <= event["control_stamp"] - stamp <= MAX_IMAGE_AGE_S for stamp in stamps)
                    or gain != evidence["gain_cells"] or baseline != evidence["baseline_gain_cells"]
                    or not useful_gain(gain, baseline)):
                raise ValueError("Camera observation step lacks fresh evidence or a clear approach")
            pending, last_door = event, None
        elif event["event"] == "door_attempt_start" and pending is not None:
            last_door = event
        elif event["event"] == "door_camera_step_end":
            if pending is None or event["robot"] != pending["robot"]:
                raise ValueError("Inconsistent camera observation step termination")
            if event["result"] == "door_selected":
                if (last_door is None or last_door["robot"] != pending["robot"]
                        or last_door["goal_id"] != pending["goal_id"]):
                    raise ValueError("A camera-to-door handoff lacks its entry assignment")
            pending = None


def audit_run(run, directory, geometry):
    from active_passage import MAX_IMAGE_AGE_S
    from passage_information import MIN_GAIN_CELLS, restore_map, unknown_corridor_cells

    rows = [row for row in csv_rows(directory / "metrics.csv")
            if float(row["elapsed_sim_s"]) <= run["horizon"]]
    events = read_json_lines(directory / "decisions.jsonl")
    header = events[0]
    visual = run["case_label"] == "registered"
    if (not rows or not header["doorway_two_stage"] or header["rgb_passage_short_approach"]
            or (header.get("rgb_passage_mode", "off") == "rerank") != visual
            or header.get("rgb_passage_mirror", False)
            or any(event["event"].startswith("gain_") for event in events)):
        raise ValueError(f"Unexpected visual or traversal settings in {directory}")
    logs = {name: node_log(directory, name + "_explorer") for name in ROBOTS}
    if any(f"[{name}] safety shield: enabled=True" not in log for name, log in logs.items()):
        raise ValueError(f"Missing LiDAR safety shield in {directory}")
    common = verify_actions(run, directory)
    common.update(audit_decisions(run, directory, logs))
    common.update(audit_rechecks(run, directory, common["recheck_requests"]))
    if header.get("doorway_rgb_preview"):
        audit_camera_previews(events, geometry, visual)
    if header.get("doorway_camera_step"):
        audit_camera_steps(events, geometry, visual)
    stages = audit_stages(events)
    crossings = passage_crossings(rows, geometry)
    counts, outcomes = Counter(), Counter()
    for item in stages:
        if item["elapsed_sim_s"] > run["horizon"]:
            continue
        phases = item["stages"]
        terminal = phases.get("door_attempt_end")
        end = terminal["elapsed_sim_s"] if terminal else run["horizon"]
        outcomes[terminal["outcome"] if terminal else "open"] += 1
        if (not item["visual_redirect"]) != (item["visual_evidence"] is None):
            raise ValueError(f"Visual attribution disagrees with evidence in {directory}")
        if item["visual_redirect"]:
            evidence = item["visual_evidence"]
            stamps = evidence["image_stamps"]
            gate, baseline = item["gate_xy"], item["lidar_gate_xy"]
            origin = item["origin_xy"]
            grid, _, _ = restore_map(item["map"])
            step = 0.20
            xs = geometry["arena"][0] + (np.arange(grid.shape[1]) + 0.5) * step
            ys = geometry["arena"][1] + (np.arange(grid.shape[0]) + 0.5) * step
            if (not visual or len(stamps) != 2 or stamps != sorted(set(stamps))
                    or any(not 0 <= item["control_stamp"] - stamp <= MAX_IMAGE_AGE_S for stamp in stamps)
                    or (baseline is not None and math.dist(gate, baseline) <= 0.65)
                    or evidence["score"]["clear_to_m"] < math.dist(origin, item["exit_xy"])
                    or evidence["gain_cells"] < MIN_GAIN_CELLS
                    or unknown_corridor_cells(grid, xs, ys, origin, gate, evidence["score"]) != evidence["gain_cells"]):
                raise ValueError(f"Visual doorway reroute lacks matching evidence in {directory}")
            counts["visual_door_redirects"] += 1
        linked = [event for event in crossings if event["robot"] == item["robot"]
                  and item["elapsed_sim_s"] <= event["wall_time_s"] <= event["far_side_time_s"] <= end]
        counted = terminal is not None and terminal["outcome"] == "reached" and bool(linked)
        counts["verified_door_crossings"] += counted
        if counted and item["visual_redirect"]:
            if header.get("doorway_rgb_preview"):
                x, y = item.get("gate_xy")
                normal = item["normal"]
                counted = any(
                    normal == ([0, -1] if event["direction"] == "north_to_south" else [0, 1])
                    and abs(y - geometry["wall_y"]) <= .40
                    and geometry["openings"][event["gate"]][0] <= x <= geometry["openings"][event["gate"]][1]
                    for event in linked)
            counts["verified_visual_crossings"] += counted
    common.update(crossing_audit(rows, geometry))
    return dict(**common, at_horizon_coverage_pct=float(rows[-1]["coverage_pct"]),
                at_horizon_time_to_90_s=threshold_time(rows, 90),
                door_attempts=len(stages), door_attempt_outcomes=json.dumps(outcomes, sort_keys=True),
                visual_door_redirects=counts["visual_door_redirects"],
                verified_door_crossings=counts["verified_door_crossings"],
                verified_visual_crossings=counts["verified_visual_crossings"],
                audited_exit_waypoints=audit_exit_commands(events, geometry),
                robot_crossings=json.dumps(crossings, sort_keys=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("diagnostics", "reserved"))
    for name in ("project", "source", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--diagnostics", type=Path)
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument("--plan-only", action="store_true")
    flags.add_argument("--audit-only", action="store_true")
    args = parser.parse_args()
    project, source, output = map(Path.resolve, (args.project, args.source, args.output))
    if args.stage == "reserved" and not args.plan_only:
        if args.diagnostics is None:
            parser.error("supply the verified diagnostic output directory")
        prove([], args.diagnostics)
    package = project / "turtlebot_ddpg"
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    tree = subprocess.check_output(["git", "-C", project, "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", project, "diff", "--quiet", "--", "turtlebot_ddpg",
                    "turtlebot3_description", "laser_filters"], check=True)
    ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
    if Path(found).resolve() != package or tree != SOURCE_TREE or digest(ddpg) != DDPG_SHA:
        raise ValueError("Use the sourced patch 49 checkout and archived DDPG weights")
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    prior, inputs, evidence = pair_plan(source)
    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.stage == "diagnostics":
            runs = [dict(run, order=1) for run in prior if run["case_label"] == "registered"]
        else:
            runs = []
            template = inputs[prior[0]["scene"]]
            for index in range(6):
                scene = f"reserved_door_{index:02d}"
                seed = 89760 + index
                geometry = reserved_geometry(index)
                world, mask = create_world(scene, geometry, output)
                order = ("lidar", "registered") if index % 2 == 0 else ("registered", "lidar")
                options = {}
                for i, condition in enumerate(order, 1):
                    runs.append(dict(prior[0], case_label=condition, scene=scene, environment_seed=seed, order=i))
                    options[condition] = dict(template["options"][condition], world_name=world,
                                              reference_obstacles_path=mask, experiment_seed=seed, gazebo_seed=seed)
                    for robot, x in enumerate((-1.65, 0, 1.65), 1):
                        options[condition].update({f"robot{robot}_x": x,
                                                   f"robot{robot}_y": geometry["spawn_y"],
                                                   f"robot{robot}_yaw": geometry["spawn_yaw"]})
                inputs[scene] = dict(template, geometry=geometry, options=options)
                evidence[scene] = dict(geometry=geometry, world_hash=digest(world), mask_hash=digest(mask))
        preserve_json(output / "experiment_manifest.json", dict(
            stage=args.stage, source_tree=tree, runs=runs, historical_and_world_inputs=evidence,
            scripts={path.name: digest(path) for path in sorted(Path(__file__).parent.glob("*.py"))
                     if not path.stem.endswith("_original")}))
        if args.plan_only:
            return

        def configure(run, plan, package, rgb, directory, actor):
            options = dict(inputs[run["scene"]]["options"][run["case_label"]], doorway_two_stage="true",
                           rgb_passage_short_approach="false", rgb_passage_strategy="passive",
                           metrics_path=directory / "metrics.csv",
                           frontier_trace_path=directory / "decisions.jsonl",
                           network_action_trace_path=directory / "actions.jsonl",
                           local_tracking_trace_dir=directory / "local_tracking")
            return [f"{name}:={value}" for name, value in options.items()]

        def verify(run, directory):
            return audit_run(run, directory, inputs[run["scene"]]["geometry"])

        results = []
        for run in runs:
            scene = inputs[run["scene"]]
            if not args.audit_only:
                recover_probe_attempt(run, PLAN, package, scene["rgb"], output, scene["actor"], configure, verify)
            result, _ = trial(run, PLAN, package, scene["rgb"], output, scene["actor"],
                              configure=configure, audit=verify, audit_only=args.audit_only)
            results.append(result)
        for scene in {row["scene"] for row in results}:
            if len({row["coverage_mask_sha256"] for row in results if row["scene"] == scene}) != 1:
                raise ValueError(f"Paired masks differ for {scene}")
        write_csv(output / "evaluation_runs.csv", results)
        print("Verified visual crossings:", sum(r["verified_visual_crossings"] for r in results), flush=True)


if __name__ == "__main__":
    main()
