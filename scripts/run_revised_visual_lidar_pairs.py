"""Compare the revised visual approach with a LiDAR-only decision path."""

import argparse
import fcntl
import json
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np

from report_visual_causal_study import door_interventions
from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import crossing_audit
from run_matched_vision_training import csv_rows, trial, write_csv
from run_policy_goal_retention import read_json_lines
from run_visual_causal_study import DDPG_SHA, audit as audit_visual
from run_visual_door_retest import CASES, SOURCE_TREE, same_coordinates
from run_wait_aligned_training import PLAN, recover_probe_attempt


ORIGINAL_PLAN = "c142d6e9216a68629ce58ac4e912ace54afe3883ccc73d7bb42cabf3fb32f521"


def pair_plan(source):
    runs, inputs, evidence = [], {}, {}
    for index, (stage, seed) in enumerate(CASES):
        archive = source / stage
        manifest_path = archive / "experiment_manifest.json"
        manifest = json.loads(manifest_path.read_text())
        observed = {}
        for condition in ("registered", "lidar"):
            run, = [row for row in manifest["runs"] if row["environment_seed"] == seed
                    and row["family"] == "door" and row["case_label"] == condition]
            marker = archive / f"eval_{run['seed']}_{condition}_{seed}.complete.json"
            record = json.loads(marker.read_text())
            path = archive / record["directory"] / "inputs.json"
            recorded = json.loads(path.read_text())
            if recorded["run"] != run or record["result"]["checkpoint_sha256"] != manifest["models"]["actor"]:
                raise ValueError(f"The archived {condition} run disagrees with its manifest")
            options = dict(arg.split(":=", 1) for arg in recorded["launch_arguments"])
            observed[condition] = run, options, digest(path)
        registered, lidar = (observed[condition][1] for condition in ("registered", "lidar"))
        varies = {"metrics_path", "frontier_trace_path", "network_action_trace_path",
                  "rgb_passage_mode", "rgb_passage_strategy"}
        if {name for name in registered.keys() | lidar.keys() if registered.get(name) != lidar.get(name)} != varies:
            raise ValueError(f"The archived arms differ outside the planned visual intervention for {seed}")
        scene = observed["registered"][0]["scene"]
        world = manifest["worlds"][scene]
        if any(digest(archive / name) != sha for name, sha in world["hashes"].items()):
            raise ValueError(f"Archived world input changed for {seed}")
        actor = Path(registered["mappo_checkpoint"])
        rgb = Path(registered["learned_vision_checkpoint"])
        models = {"actor": digest(actor), "rgb": digest(rgb), "ddpg": DDPG_SHA}
        if models != manifest["models"]:
            raise ValueError(f"Archived model changed for {seed}")
        inputs[scene] = dict(actor=actor, rgb=rgb, geometry=world["geometry"],
                             options={condition: observed[condition][1] for condition in observed})
        evidence[scene] = dict(manifest_sha256=digest(manifest_path), world_files=world["hashes"], models=models,
                               historical_launches={condition: observed[condition][2] for condition in observed})
        order = ("lidar", "registered") if index == 0 else ("registered", "lidar")
        runs.extend(dict(observed[condition][0], order=i) for i, condition in enumerate(order, 1))
    return runs, inputs, evidence


def configure(run, plan, package, rgb, directory, actor, options):
    registered = run["case_label"] == "registered"
    launch = dict(options[run["case_label"]], metrics_path=directory / "metrics.csv",
                  frontier_trace_path=directory / "decisions.jsonl",
                  network_action_trace_path=directory / "actions.jsonl",
                  local_tracking_trace_dir=directory / "local_tracking",
                  rgb_passage_short_approach=str(registered).lower())
    return [f"{name}:={value}" for name, value in launch.items()]


def audit_approaches(directory, geometry, events):
    from exploration_coordinator import GRID_RES, Coordinator, configure_world
    from near_goal_tracking import near_goal_command
    from passage_information import restore_map

    configure_world("passage_audit")
    planner = Coordinator.__new__(Coordinator)
    planner._control_now = lambda: 0.0
    planner._frontier_trace_snapshot = lambda: (0.0, 0.0)
    planner.frontier_trace = SimpleNamespace(record=lambda event, **row: None)
    checked = issued = tracked = held = 0
    for event in events:
        if event["event"] != "passage_approach_waypoint":
            continue
        planner.grid, _, _ = restore_map(event["map"])
        height, width = planner.grid.shape
        planner.xs = geometry["arena"][0] + (np.arange(width) + 0.5) * GRID_RES
        planner.ys = geometry["arena"][1] + (np.arange(height) + 0.5) * GRID_RES
        robot = event["robot"]
        planner.current_goal_id = {robot: event["goal_id"]}
        waypoint, path = planner._passage_short_waypoint(robot, np.asarray(event["origin_xy"]), event["goal_xy"])
        if (not same_coordinates(path, event["route_xy"])
                or not same_coordinates(waypoint, event["published_xy"])):
            raise ValueError(f"Visual approach route or waypoint differs in {directory}")
        checked += 1
        issued += waypoint is not None

    for robot in ("robot1", "robot2", "robot3"):
        for event in read_json_lines(directory / "local_tracking" / f"{robot}.jsonl"):
            source = event["source"]
            if source not in ("passage_hold", "passage_track"):
                continue
            expected = near_goal_command(event["distance_m"], event["bearing_rad"],
                                         event["min_laser_m"], event["sim_s"] - event["scan_s"])
            if source == "passage_hold":
                if expected is not None or event["linear_mps"] != 0 or event["angular_rps"] != 0:
                    raise ValueError(f"Unexpected geometric stop in {directory}")
                held += 1
            else:
                if (expected is None or not math.isclose(expected[0], event["requested_mps"], abs_tol=1e-6)
                        or not math.isclose(expected[1], event["angular_rps"], abs_tol=1e-6)
                        or not 0 <= event["linear_mps"] <= event["requested_mps"]):
                    raise ValueError(f"Unexpected geometric command in {directory}")
                tracked += 1
    return dict(approach_checks=checked, approach_waypoints=issued,
                passage_track_steps=tracked, passage_hold_steps=held)


def audit_paired(run, directory, geometry):
    rows = [row for row in csv_rows(directory / "metrics.csv")
            if float(row["elapsed_sim_s"]) <= run["horizon"]]
    events = read_json_lines(directory / "decisions.jsonl")
    if (events[0]["rgb_passage_short_approach"] != (run["case_label"] == "registered")
            or events[0].get("rgb_passage_mirror") or not rows):
        raise ValueError(f"Unexpected visual approach mode in {directory}")
    result = audit_visual(run, directory, geometry)
    if run["case_label"] == "registered":
        result.update(audit_approaches(directory, geometry, events))
    else:
        for robot in ("robot1", "robot2", "robot3"):
            if any(row["source"] in ("passage_track", "passage_hold") for row in read_json_lines(
                    directory / "local_tracking" / f"{robot}.jsonl")):
                raise ValueError(f"Visual tracking leaked into the LiDAR run {directory}")
    result.update(crossing_audit(rows, geometry))
    result.update(door_interventions(events, rows, geometry, run["horizon"]))
    result["coverage_at_horizon_pct"] = float(rows[-1]["coverage_pct"])
    return result


def preserve_plan(output, current, recover_audit):
    manifest_path = output / "experiment_manifest.json"
    if not recover_audit:
        preserve_json(manifest_path, current)
        return
    if digest(manifest_path) != ORIGINAL_PLAN:
        raise ValueError("Audit recovery requires the archived paired experiment plan")
    prior = json.loads(manifest_path.read_text())
    name = Path(__file__).name
    if dict(prior, scripts=dict(prior["scripts"], **{name: current["scripts"][name]})) != current:
        raise ValueError("Audit recovery may only update the paired verification script")
    preserve_json(output / "audit_revision.json", dict(
        original_manifest_sha256=ORIGINAL_PLAN, revised_script_sha256=current["scripts"][name],
        reason="Use the deployed grid-centre arithmetic when replaying short waypoints."))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("project", "source", "output"):
        parser.add_argument(name, type=Path)
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument("--plan-only", action="store_true")
    flags.add_argument("--audit-only", action="store_true")
    parser.add_argument("--recover-audit", action="store_true")
    args = parser.parse_args()
    project, source, output = map(Path.resolve, (args.project, args.source, args.output))
    package = project / "turtlebot_ddpg"
    ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    tree = subprocess.check_output(["git", "-C", project, "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", project, "diff", "--quiet", "--", "turtlebot_ddpg",
                    "turtlebot3_description", "laser_filters"], check=True)
    if Path(found).resolve() != package or tree != SOURCE_TREE or digest(ddpg) != DDPG_SHA:
        raise ValueError("Use the sourced patch 47 checkout and the archived DDPG weights")
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    runs, inputs, evidence = pair_plan(source)
    scripts = ("audit_gain_passage.py", "report_visual_causal_study.py", "run_clearance_study.py",
               "run_dynamic_passage_study.py", "run_matched_vision_training.py", "run_policy_goal_retention.py",
               "run_visual_causal_study.py", "run_visual_door_retest.py", "run_wait_aligned_training.py",
               "run_wait_margin_study.py", Path(__file__).name)
    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        manifest = dict(
            source_tree=tree, runs=runs, historical_inputs=evidence,
            scripts={name: digest(Path(__file__).with_name(name)) for name in scripts})
        preserve_plan(output, manifest, args.recover_audit)
        if args.plan_only:
            return

        def configure_run(run, plan, package, rgb, directory, actor):
            return configure(run, plan, package, rgb, directory, actor, inputs[run["scene"]]["options"])

        results = []
        for run in runs:
            scene = inputs[run["scene"]]

            def verify(run, directory):
                return audit_paired(run, directory, inputs[run["scene"]]["geometry"])

            if not args.audit_only:
                recover_probe_attempt(run, PLAN, package, scene["rgb"], output, scene["actor"], configure_run, verify)
            result, _ = trial(run, PLAN, package, scene["rgb"], output, scene["actor"],
                              configure=configure_run, audit=verify, audit_only=args.audit_only)
            results.append(result)
        for name in inputs:
            if len({row["coverage_mask_sha256"] for row in results if row["scene"] == name}) != 1:
                raise ValueError(f"The arms used different coverage masks for {name}")
        fields = sorted(set().union(*(row.keys() for row in results)))
        write_csv(output / "evaluation_runs.csv", [{key: row.get(key) for key in fields} for row in results])


if __name__ == "__main__":
    main()

