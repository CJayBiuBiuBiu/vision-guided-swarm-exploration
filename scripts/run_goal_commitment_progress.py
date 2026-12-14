"""Retest the Offset Switchback commitment rule with a single frozen actor."""

import argparse
import fcntl
import json
import math
from pathlib import Path
import subprocess

from audit_goal_commitment import audit_goal_commitment
from run_clearance_study import digest, preserve_json
from run_matched_vision_training import csv_rows, trial, write_csv
from run_policy_goal_retention import read_json_lines
from run_wait_margin_study import ROBOTS, node_log, verify_actions
from run_wait_aligned_training import PLAN, recover_probe_attempt


SOURCE_TREE = "da7b5423e3b132653b3cb239ad01685dc080f22a"
WAYPOINT_TREE = "b89fbaa85aa881a6fa549206318a1c20e92a546d"
ACTOR = "79f534a3931b8ae4edc83ba7c1fcd03fe904b141f80b36ea50d43a801889f756"
WORLD = "b2380e60e96bfb930e17c60e620ee30e1320d91601c17225f6844936c1a315c4"
REFERENCE = "c125ed959232e6ada1977043aafd762e609370a44d3ec53d1b27da2fc68c85f5"
RGB = "b3115535d34539e380d69335be76f7822ab2eeb9afab5a10674c951030217d21"
DDPG = "2eae93434e7cc755f15992a73edec561ae2569e0573c4b9faf6b4d85a443bc21"
SMOKE_PLAN = "45aa2e423bcc0020f864429f4c54b4127d0eb3774c23d78082dd8c07d8b82269"


def audit(run, directory):
    trace = read_json_lines(directory / "decisions.jsonl")
    action_trace = read_json_lines(directory / "actions.jsonl")
    needs_progress = run["goal_commitment_require_progress"]
    uses_waypoint = run.get("goal_commitment_waypoint_progress", False)
    header = trace[0]
    rows = csv_rows(directory / "metrics.csv")
    if (header["goal_commitment_require_progress"] != needs_progress
            or header.get("goal_commitment_waypoint_progress", False) != uses_waypoint
            or header["policy_wait_margin"] != 0
            or header["waypoint_visibility_mode"] != "corner_safe"
            or {row["control_progress_mode"] for row in rows} != {"observed_free_area"}
            or any(int(row["tail_completion_activations"]) for row in rows)
            or any(f"[{robot}] safety shield: enabled=True" not in node_log(directory, robot + "_explorer")
                   for robot in ROBOTS)):
        raise ValueError(f"Unexpected control settings in {directory}")
    masked_keys = set()
    for row in trace:
        if row["event"] != "goal_commitment_mask":
            continue
        masked_keys.add((row["robot"], row["observation_stamp_ns"]))
        evidence = row.get("progress_evidence")
        anchor = row.get("progress_waypoint_xy")
        if (anchor is not None) != uses_waypoint:
            raise ValueError(f"Progress mask has the wrong waypoint evidence in {directory}")
        if needs_progress:
            (earlier, start, distance_before), (later, end, distance_after) = evidence
            if (not 0 <= row["control_stamp"] - later <= 0.35
                    or not 0.65 <= later - earlier <= 1.25
                    or math.dist(start, end) < 0.08 or distance_before - distance_after < 0.10):
                raise ValueError(f"Progress mask lacks motion evidence in {directory}")
            if uses_waypoint and not (math.isclose(math.dist(start, anchor), distance_before)
                                      and math.isclose(math.dist(end, anchor), distance_after)):
                raise ValueError(f"Recorded progress does not match the commanded waypoint in {directory}")
        elif evidence is not None:
            raise ValueError(f"Unexpected progress evidence in {directory}")
    consumed = [row for row in action_trace if (row["robot"], row["observation_stamp_ns"]) in masked_keys]
    if any(row["can_wait"] or row["action_index"] == 49 for row in consumed):
        raise ValueError(f"Evaluation offered WAIT on a masked observation in {directory}")
    checked = audit_goal_commitment(run, trace, directory)
    if len(consumed) != checked["commitment_actions"]:
        raise ValueError(f"Action and mask logs disagree in {directory}")
    return dict(**checked, **verify_actions(run, directory))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("ros_project", "smoke", "rgb", "output"):
        parser.add_argument(argument, type=Path)
    parser.add_argument("--plan-only", action="store_true")
    parser.add_argument("--audit-only", action="store_true")
    parser.add_argument("--waypoint-only", action="store_true",
                        help="run the follow-up using the stable commanded waypoint from patch 45")
    args = parser.parse_args()
    project, smoke, rgb, output = (path.resolve() for path in
                                   (args.ros_project, args.smoke, args.rgb, args.output))
    package = project / "turtlebot_ddpg"
    tree = subprocess.check_output(["git", "-C", project, "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", project, "diff", "--quiet", "--",
                    "turtlebot_ddpg", "turtlebot3_description", "laser_filters"], check=True)
    expected_tree = WAYPOINT_TREE if args.waypoint_only else SOURCE_TREE
    if tree != expected_tree or Path(subprocess.check_output(
            ["rospack", "find", "turtlebot_ddpg"], text=True).strip()).resolve() != package:
        raise ValueError("Source the ROS checkout for the selected progress measurement")
    marker = json.loads((smoke / "eval_62601_no_commitment_88501.complete.json").read_text())
    inputs = json.loads((smoke / marker["directory"] / "inputs.json").read_text())
    parent = json.loads((smoke / "train_62601_no_commitment_episode_017.complete.json").read_text())
    actor = smoke / parent["directory"] / "endpoint.pt"
    world = smoke / "offset_switchback.world"
    reference = smoke / "offset_switchback_reference.json"
    ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
    hashes = {str(path.name): digest(path) for path in (actor, world, reference, ddpg, rgb)}
    if ([digest(path) for path in (actor, world, reference, rgb, ddpg, smoke / "experiment_manifest.json")]
            != [ACTOR, WORLD, REFERENCE, RGB, DDPG, SMOKE_PLAN]
            or parent["result"]["updates"] != 68):
        raise ValueError("Frozen actor, map, or low-level controller changed")
    base = dict(option.split(":=", 1) for option in inputs["launch_arguments"])
    if (base["experiment_seed"] != "88501" or base["gazebo_seed"] != "88501"
            or inputs["checkpoint_input_sha256"] != ACTOR
            or (base["clearance_actor_cue"], base["clearance_rules_cue"]) != ("lidar", "lidar")
            or base["network_deterministic"] != "true"):
        raise ValueError("Prior control condition differs")

    def configure(run, plan, package, rgb, directory, checkpoint):
        arguments = dict(base, max_simulation_seconds=run["horizon"], world_name=world,
                         reference_obstacles_path=reference, learned_vision_checkpoint=rgb,
                         mappo_checkpoint=checkpoint, metrics_path=directory / "metrics.csv",
                         frontier_trace_path=directory / "decisions.jsonl",
                         network_action_trace_path=directory / "actions.jsonl",
                         goal_commitment_s=run["goal_commitment_s"],
                         goal_commitment_require_progress=str(run["goal_commitment_require_progress"]).lower())
        if args.waypoint_only:
            arguments["goal_commitment_waypoint_progress"] = "true"
        return [f"{name}:={value}" for name, value in arguments.items()]

    runs = [dict(inputs["run"], horizon=300, case_label=label, goal_commitment_s=window,
                 goal_commitment_require_progress=needs_progress)
            for label, window, needs_progress in (("progress", 2.25, True),
                                                    ("off", 0.0, False), ("fixed", 2.25, False))]
    if args.waypoint_only:
        runs = [dict(runs[0], case_label="waypoint_progress", goal_commitment_waypoint_progress=True)]
    scripts = ("audit_goal_commitment.py", "run_matched_vision_training.py", "run_policy_goal_retention.py",
               "run_wait_margin_study.py", "run_clearance_study.py", "run_wait_aligned_training.py", Path(__file__).name)
    output.mkdir(parents=True, exist_ok=True)
    # All formal ROS/Gazebo runners share this lock on the simulation host.
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        preserve_json(output / "experiment_manifest.json", dict(
            source_tree=tree, prior_manifest_sha256=SMOKE_PLAN, plan=PLAN, runs=runs, hashes=hashes,
            prior_launch_inputs_sha256=digest(smoke / marker["directory"] / "inputs.json"),
            scripts={name: digest(Path(__file__).with_name(name)) for name in scripts}))
        if args.plan_only:
            return
        results = []
        for run in runs:
            if not args.audit_only:
                recover_probe_attempt(run, PLAN, package, rgb, output, actor, configure, audit)
            result, directory = trial(run, PLAN, package, rgb, output, actor, configure=configure,
                                      audit=audit, audit_only=args.audit_only)
            samples = csv_rows(directory / "metrics.csv")
            before_end = [row for row in samples if float(row["elapsed_sim_s"]) <= run["horizon"]]
            early = next(row for row in reversed(before_end) if float(row["elapsed_sim_s"]) <= 120)
            end = before_end[-1]
            events = read_json_lines(directory / "decisions.jsonl")
            early_cancels = sum(event["event"] == "policy_wait" and not event["keep"]
                                and event["active_frontier_id"] is not None and event["goal_age_s"] < 2
                                and event["elapsed_sim_s"] <= run["horizon"] for event in events)
            results.append(dict(**result, coverage_120_pct=float(early["coverage_pct"]),
                                coverage_300_pct=float(end["coverage_pct"]),
                                sample_300_s=float(end["elapsed_sim_s"]),
                                early_goal_cancellations=early_cancels))
        if len({row["coverage_mask_sha256"] for row in results}) != 1:
            raise ValueError("Coverage scoring masks differ")
        write_csv(output / "evaluation_runs.csv", results)


if __name__ == "__main__":
    main()
