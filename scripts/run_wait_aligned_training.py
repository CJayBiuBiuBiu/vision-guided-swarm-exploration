"""Train a LiDAR MAPPO policy using the deployment waypoint-retirement semantics."""

import argparse
import fcntl
import json
from pathlib import Path
import subprocess
import sys

from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import create_world, crossing_audit
from run_frontier_release_study import HOLDOUT, schedule as passage_schedule
from run_matched_vision_training import csv_rows, trial, trial_configs, write_csv
from run_policy_goal_retention import SHIELD_CLEARANCE, audit_decisions, read_json_lines
from run_vision_training_extension import load_endpoint
from run_wait_margin_study import ROBOTS, node_log, verify_actions


SOURCE_TREE = "c920faabc81deeea4ee8d75dc374cd99f04c2a0d"
TRAIN_MAPS = ("hu_aligned", "hu_layout_c")
TEST_MAPS = (HOLDOUT, "offset_switchback")
PLAN = dict(rollout_steps=12, updates_per_episode=4, decision_interval_s=1.5)


def schedule(stage):
    smoke = stage == "smoke"
    seeds = (62600,) if smoke else (62600, 62601, 62602)
    episodes = 2 if smoke else 16
    budgets = (8,) if smoke else (32, 64)
    for index, seed in enumerate(seeds):
        for episode in range(1, episodes + 1):
            offset = (100 if smoke else 0) + 20 * index + episode
            yield dict(stage="train", seed=seed, episode=episode, cue="lidar",
                       rule_cue="lidar", wait_mode="cancel",
                       environment_seed=82000 + offset, episode_seed=83000 + offset,
                       layout=TRAIN_MAPS[(episode + index) % len(TRAIN_MAPS)], horizon=108)
    for index, seed in enumerate(seeds):
        for case, scene in enumerate(TEST_MAPS[:1] if smoke else TEST_MAPS):
            endpoints = (0, *budgets)
            order = endpoints if (index + case) % 2 == 0 else endpoints[::-1]
            for budget in order:
                yield dict(stage="eval", seed=seed, cue="lidar",
                           case_label=f"aligned_{budget}" if budget else "legacy_32",
                           rule_cue="lidar", wait_mode="cancel", strategy="cancel",
                           environment_seed=84000 + 10 * index + case + 100 * smoke,
                           layout="passage_audit", scene=scene,
                           horizon=65 if smoke else 120, budget=budget)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("smoke", "formal"))
    parser.add_argument("ros_project", type=Path)
    parser.add_argument("legacy_output", type=Path)
    parser.add_argument("rgb", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--audit-only", action="store_true")
    parser.add_argument("--plan-only", action="store_true")
    args = parser.parse_args()
    project, legacy, rgb, output = (p.resolve() for p in (
        args.ros_project, args.legacy_output, args.rgb, args.output))
    package = project / "turtlebot_ddpg"
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    tree = subprocess.check_output(["git", "-C", str(project), "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", str(project), "diff", "--quiet", "--",
                    "turtlebot_ddpg", "turtlebot3_description", "laser_filters"], check=True)
    if Path(found).resolve() != package or tree != SOURCE_TREE:
        raise ValueError("Use the ROS workspace matching the published source fingerprint")

    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    runs = list(schedule(args.stage))
    _, geometries = passage_schedule("formal")
    baselines = {}
    for seed in {run["seed"] for run in runs}:
        marker = legacy / f"train_{seed}_lidar_episode_016.complete.json"
        record = json.loads(marker.read_text())
        path = legacy / record["directory"] / "endpoint.pt"
        if digest(path) != record["result"]["endpoint_sha256"]:
            raise ValueError(f"Legacy checkpoint fingerprint differs: {path}")
        baselines[seed] = path

    def configure(run, plan, package, rgb, directory, checkpoint):
        common = trial_configs(run, plan, package, rgb, directory, checkpoint)
        overrides = dict(control_progress_mode="observed_free_area", policy_wait_mode="cancel",
                         policy_wait_margin=0, policy_on_empty_frontiers="true",
                         route_recovery_mode="guarded", frontier_release_mode="narrow",
                         waypoint_visibility_mode="corner_safe", local_tracking_mode="near_goal",
                         safety_shield_enabled="true", near_collision_clear_range=SHIELD_CLEARANCE,
                         rgb_passage_mode="off", tail_completion_enabled="false",
                         frontier_trace_path=directory / "decisions.jsonl")
        if run["stage"] == "eval":
            path, reference = worlds[run["scene"]]
            geometry = geometries[run["scene"]]
            overrides.update(world_name=path, reference_obstacles_path=reference,
                             network_action_trace_path=directory / "actions.jsonl")
            for i, x in enumerate((-1.65, 0.0, 1.65), 1):
                overrides.update({f"robot{i}_x": x, f"robot{i}_y": geometry["spawn_y"],
                                  f"robot{i}_yaw": geometry["spawn_yaw"]})
        return [option for option in common if option.split(":=", 1)[0] not in overrides] + [
            f"{key}:={value}" for key, value in overrides.items()]

    def audit(run, directory):
        training = run["stage"] == "train"
        trace = read_json_lines(directory / "decisions.jsonl")
        header = trace[0]
        metrics = csv_rows(directory / "metrics.csv")
        if (header["reward_only_coverage"] != training or header["policy_wait_margin"] != 0
                or header["waypoint_visibility_mode"] != "corner_safe"
                or not header["policy_on_empty_frontiers"]
                or {row["control_progress_mode"] for row in metrics} != {"observed_free_area"}
                or any(int(row["tail_completion_activations"]) for row in metrics)):
            raise ValueError(f"Runtime controller or coverage reward differed in {directory}")
        if training:
            rewards = csv_rows(directory / "diagnostics.csv")
            if not any(float(row["coverage_gain_sum"]) > 0 for row in rewards):
                raise ValueError(f"No coverage reward reached the trainer in {directory}")
        logs = {name: node_log(directory, name + "_explorer") for name in ROBOTS}
        if any(f"[{name}] safety shield: enabled=True" not in log for name, log in logs.items()):
            raise ValueError(f"Missing runtime safety shield in {directory}")
        detail = audit_decisions(run, directory, logs)
        if training:
            detail["last_update_coverage_pct"] = float(rewards[-1]["coverage_pct"])
        else:
            detail.update(verify_actions(run, directory), **crossing_audit(metrics, geometries[run["scene"]]))
        return detail

    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        scenes = {run["scene"] for run in runs if run["stage"] == "eval"}
        worlds = {scene: create_world(scene, geometries[scene], output) for scene in sorted(scenes)}
        preserve_json(output / "experiment_manifest.json", dict(
            stage=args.stage, source_tree=tree, plan=PLAN, runs=runs,
            inputs=dict(rgb=digest(rgb),
                        ddpg=digest(package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"),
                        legacy={str(seed): digest(path) for seed, path in sorted(baselines.items())},
                        runtime_worlds={scene: [digest(p) for p in files] for scene, files in worlds.items()},
                        training_worlds={layout: digest(package / "worlds" / f"{layout}_arena.world")
                                         for layout in TRAIN_MAPS},
                        scripts={name: digest(Path(__file__).with_name(name)) for name in (
                            Path(__file__).name, "run_matched_vision_training.py",
                            "run_policy_goal_retention.py", "run_wait_margin_study.py")})))
        if args.plan_only:
            return

        history, training, evaluation = {}, [], []
        for run in runs:
            seed = run["seed"]
            is_training = run["stage"] == "train"
            parent_updates = (run["episode"] - 1) * PLAN["updates_per_episode"] if is_training else run["budget"]
            parent = (history.get((seed, parent_updates)) if is_training
                      else baselines[seed] if parent_updates == 0 else history[seed, parent_updates])
            if is_training and parent_updates and parent is None:
                raise ValueError("Missing accepted predecessor checkpoint")
            result, directory = trial(run, PLAN, package, rgb, output, parent,
                                      configure=configure, audit=audit, audit_only=args.audit_only)
            if is_training:
                if parent is not None:
                    fingerprint = load_endpoint(parent, seed, parent_updates, PLAN["rollout_steps"])
                    if result["input_weights_sha256"] != fingerprint:
                        raise ValueError(f"Trainer loaded different weights in {directory}")
                history[seed, result["updates"]] = directory / "endpoint.pt"
                training.append(result)
            else:
                evaluation.append(result)
        if args.stage == "smoke" and any(not sum(r["waypoint_retires_received"] for r in phase)
                                         for phase in (training, evaluation)):
            raise ValueError("Smoke test did not observe retired waypoints in both phases")
        for scene in scenes:
            if len({row["coverage_mask_sha256"] for row in evaluation if row["scene"] == scene}) != 1:
                raise ValueError(f"Reference masks differ for {scene}")
        write_csv(output / "training_runs.csv", training)
        write_csv(output / "evaluation_runs.csv", evaluation)


if __name__ == "__main__":
    main()
