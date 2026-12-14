"""Retest visual redirects on the exact archived door worlds and seeds."""

import argparse
from contextlib import ExitStack
import fcntl
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

from run_clearance_study import digest, preserve_json
from run_matched_vision_training import csv_rows, trial, write_csv
from run_policy_goal_retention import read_json_lines
from run_visual_causal_study import audit as audit_visual
from run_wait_aligned_training import PLAN, recover_probe_attempt
from run_wait_margin_study import ROBOTS


SOURCE_TREE = "c97b0212f46544fa568ed835a4354aae836c7f0d"
ORIGINAL_PLAN = "8006f29ae7755588a95e97f7acdde25ead7a59ab19d32016f82f1c4faf1fb516"
CASES = (("smoke", 71323), ("confirmation", 89400))


def same_coordinates(expected, recorded):
    if expected is None or recorded is None:
        return expected is recorded
    return np.shape(expected) == np.shape(recorded) and np.allclose(
        expected, recorded, rtol=0, atol=1e-9)


def preserve_audit_revision(output, expected):
    original_path = output / "experiment_manifest.json"
    if digest(original_path) != ORIGINAL_PLAN:
        raise ValueError("Audit recovery requires the original frozen doorway plan")
    original = json.loads(original_path.read_text())
    script = Path(__file__).name
    scripts = original["scripts"]
    normalized = dict(original, scripts=dict(scripts, **{script: expected["scripts"][script]}))
    if normalized != expected:
        raise ValueError("Audit recovery cannot change launch inputs, models or other scripts")
    preserve_json(output / "audit_revision_manifest.json", dict(
        original_plan_sha256=ORIGINAL_PLAN,
        revised_script_sha256=expected["scripts"][script],
        reason="Allow 1e-9 m coordinate round-off when reconstructing logged routes and waypoints."))


def audit_execution(run, directory, geometry):
    from active_passage import PASSAGE_APPROACH_LOOKAHEAD_M
    from exploration_coordinator import astar_grid, waypoint_along_path
    from near_goal_tracking import near_goal_command
    from passage_information import restore_map
    from waypoint_visibility import passage_clearance_grid, visible_lookahead

    result = audit_visual(dict(run, case_label="registered"), directory, geometry)
    trace = read_json_lines(directory / "decisions.jsonl")
    short = run["case_label"] == "short_approach"
    if trace[0]["rgb_passage_short_approach"] != short:
        raise ValueError(f"Unexpected visual approach mode in {directory}")
    checked = issued = held = tracked = 0
    cached_maps = {}
    for event in trace:
        if event["event"] != "passage_approach_waypoint":
            continue
        if not short:
            raise ValueError(f"New planner ran in the original arm in {directory}")
        key = json.dumps(event["map"], sort_keys=True, separators=(",", ":"))
        if key not in cached_maps:
            cached_maps[key] = restore_map(event["map"])
        raw, xs, ys = cached_maps[key]
        def cell(x, y):
            return (int(np.clip((x - geometry["arena"][0]) / 0.2, 0, len(xs) - 1)),
                    int(np.clip((y - geometry["arena"][1]) / 0.2, 0, len(ys) - 1)))

        pos, goal = np.array(event["origin_xy"]), event["goal_xy"]
        start, end = cell(*pos), cell(*goal)
        padded = passage_clearance_grid(raw, start)
        cells = (None if padded[end[1], end[0]] == 2 else
                 astar_grid(padded, start, end, allow_unknown=True, unknown_cost=2.0,
                            avoid_occupied_corners=True))
        path = [[float(xs[x]), float(ys[y])] for x, y in cells] if cells else []
        if not same_coordinates(path, event["route_xy"]):
            raise ValueError(f"Visual approach route differs in {directory}")
        target = None
        if path:
            requested = waypoint_along_path(path, pos, PASSAGE_APPROACH_LOOKAHEAD_M)
            goal = visible_lookahead(padded, pos, path, requested, cell, PASSAGE_APPROACH_LOOKAHEAD_M,
                                     avoid_occupied_corners=True)
            if goal is not None and math.dist(pos, goal) <= 1.0 and cell(*goal) != start:
                target = goal.tolist()
        if not same_coordinates(target, event["published_xy"]):
            raise ValueError(f"Visual approach waypoint differs in {directory}")
        checked += 1
        issued += target is not None

    for robot in ROBOTS:
        for event in read_json_lines(directory / "local_tracking" / f"{robot}.jsonl"):
            source = event["source"]
            if source not in ("passage_hold", "passage_track"):
                continue
            if not short:
                raise ValueError(f"New local tracking ran in the original arm in {directory}")
            expected = near_goal_command(event["distance_m"], event["bearing_rad"],
                                         event["min_laser_m"], event["sim_s"] - event["scan_s"])
            if source == "passage_hold":
                if expected is not None or event["linear_mps"] != 0.0 or event["angular_rps"] != 0.0:
                    raise ValueError(f"Invalid passage stop in {directory}")
                held += 1
            else:
                if (expected is None or not math.isclose(expected[0], event["requested_mps"], abs_tol=1e-6)
                        or not math.isclose(expected[1], event["angular_rps"], abs_tol=1e-6)
                        or not 0.0 <= event["linear_mps"] <= event["requested_mps"]):
                    raise ValueError(f"Invalid geometric command in {directory}")
                tracked += 1
    return dict(**result, approach_checks=checked, approach_waypoints=issued,
                passage_track_steps=tracked, passage_hold_steps=held,
                low_clearance_goal_rejections=sum(
                    row["event"] == "policy_recheck_continue" and row["reason"] == "clearance_low"
                    and row["active_frontier_id"] is not None for row in trace))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("project", "source", "output"):
        parser.add_argument(name, type=Path)
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument("--plan-only", action="store_true")
    flags.add_argument("--audit-only", action="store_true")
    parser.add_argument("--recover-audit", action="store_true",
                        help="Reuse the frozen retest output after correcting the coordinate audit")
    args = parser.parse_args()
    project, source, output = map(Path.resolve, (args.project, args.source, args.output))
    package = project / "turtlebot_ddpg"
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    tree = subprocess.check_output(["git", "-C", project, "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", project, "diff", "--quiet", "--", "turtlebot_ddpg",
                    "turtlebot3_description", "laser_filters"], check=True)
    if Path(found).resolve() != package or tree != SOURCE_TREE:
        raise ValueError("Use the sourced checkout built through patch 47")
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
    runs, worlds, original, input_hashes = [], {}, {}, {}
    for index, (stage, seed) in enumerate(CASES):
        prior = source / stage
        path = prior / "experiment_manifest.json"
        manifest = json.loads(path.read_text())
        reference = next(run for run in manifest["runs"] if run["environment_seed"] == seed
                         and run["case_label"] == "registered" and run["family"] == "door")
        name = reference["scene"]
        marker = json.loads((prior / f"eval_{reference['seed']}_registered_{seed}.complete.json").read_text())
        record_path = prior / marker["directory"] / "inputs.json"
        record = json.loads(record_path.read_text())
        if record["run"] != reference:
            raise ValueError(f"Archived registered trial differs for seed {seed}")
        options = dict(arg.split(":=", 1) for arg in record["launch_arguments"])
        actor = Path(options["mappo_checkpoint"])
        rgb = Path(options["learned_vision_checkpoint"])
        models = {key: digest(value) for key, value in (("actor", actor), ("rgb", rgb), ("ddpg", ddpg))}
        geometry = manifest["worlds"][name]
        for filename, expected in geometry["hashes"].items():
            if digest(prior / filename) != expected:
                raise ValueError(f"World file changed in {prior}")
        if models != manifest["models"] or marker["result"]["checkpoint_sha256"] != models["actor"]:
            raise ValueError(f"Model fingerprint differs for seed {seed}")
        original[name] = options, actor, rgb
        worlds[name] = geometry["geometry"]
        input_hashes[name] = dict(manifest=digest(path), launch=digest(record_path), models=models,
                                  world_files=geometry["hashes"])
        arms = ("original", "short_approach") if index == 0 else ("short_approach", "original")
        runs.extend(dict(reference, case_label=arm, order=i) for i, arm in enumerate(arms, 1))

    def configure(run, plan, package, rgb, directory, actor):
        old, _, _ = original[run["scene"]]
        options = dict(old, metrics_path=directory / "metrics.csv",
                       frontier_trace_path=directory / "decisions.jsonl",
                       network_action_trace_path=directory / "actions.jsonl",
                       local_tracking_trace_dir=directory / "local_tracking",
                       rgb_passage_short_approach=str(run["case_label"] == "short_approach").lower())
        return [f"{name}:={value}" for name, value in options.items()]

    def audit(run, directory):
        return audit_execution(run, directory, worlds[run["scene"]])

    output.mkdir(parents=True, exist_ok=True)
    with ExitStack() as locks:
        paths = [output / ".experiment.lock"]
        if not args.plan_only:
            paths.append(Path.home() / ".vision_gazebo_experiment.lock")
        for path in paths:
            lock = locks.enter_context(path.open("a"))
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        scripts = ("run_visual_causal_study.py", "run_wait_aligned_training.py", "run_matched_vision_training.py",
                   "run_policy_goal_retention.py", "run_wait_margin_study.py", "audit_gain_passage.py",
                   "run_dynamic_passage_study.py", "run_clearance_study.py", Path(__file__).name)
        manifest = dict(tree=tree, runs=runs, archived_inputs=input_hashes,
                        scripts={name: digest(Path(__file__).with_name(name)) for name in scripts})
        if args.recover_audit:
            preserve_audit_revision(output, manifest)
        else:
            preserve_json(output / "experiment_manifest.json", manifest)
        if args.plan_only:
            return
        results = []
        for run in runs:
            _, actor, rgb = original[run["scene"]]
            if not args.audit_only:
                recover_probe_attempt(run, PLAN, package, rgb, output, actor, configure, audit)
            result, _ = trial(run, PLAN, package, rgb, output, actor, configure=configure,
                              audit=audit, audit_only=args.audit_only)
            results.append(result)
        for scene in worlds:
            if len({row["coverage_mask_sha256"] for row in results if row["scene"] == scene}) != 1:
                raise ValueError(f"Coverage denominator differs for {scene}")
        write_csv(output / "evaluation_runs.csv", results)


if __name__ == "__main__":
    main()
