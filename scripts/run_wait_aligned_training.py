"""Train a LiDAR MAPPO policy using the deployment waypoint-retirement semantics."""

import argparse
from contextlib import ExitStack
import fcntl
import json
import math
from pathlib import Path
import subprocess
import sys

from cooldown_holdout_plan import HOLDOUT_STAGES, cooldown_schedule, geometries as cooldown_geometries
from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import create_world, crossing_audit
from run_frontier_release_study import HOLDOUT, schedule as passage_schedule
from run_matched_vision_training import csv_rows, run_name, trial, trial_configs, verify_trial, write_csv
from run_policy_goal_retention import SHIELD_CLEARANCE, audit_decisions, read_json_lines
from run_route_recovery_study import schedule as route_schedule
from run_vision_training_extension import load_endpoint
from run_wait_margin_study import ROBOTS, node_log, verify_actions


SOURCE_TREE = "c920faabc81deeea4ee8d75dc374cd99f04c2a0d"
TRAIN_MAPS = ("hu_aligned", "hu_layout_c")
TEST_MAPS = (HOLDOUT, "offset_switchback")
PLAN = dict(rollout_steps=12, updates_per_episode=4, decision_interval_s=1.5)
CURRICULUM_PARENT_SHA256 = "5c970a8008e0db57319bfb57d4ed827e422e77eb199d0312159cf52a35742462"
OPENING_PROBE_SOURCE_TREE = "a6615561913af3b96f368e4574f092947501ae0d"
OPENING_PROBE_FOLLOWUP_TREE = "111f400b1d2e71550bf2bdb377f1759345334767"
OPENING_EXECUTION_TREE = "02779f0eb9c119b10e6ff9b8cd33fbfb0d5065a5"
POST_PROBE_RETRY_TREE = "84e005c6a16e80dffb2a3ed0356b6a2460ff57a6"
ATTENUATED_STALL_TREE = "40e21a3c9798056e6762ddb665789638db371c21"
RECOVERY_WINDOW_TREE = "af6bdbb92463f26f878b6f579ae8b0b2c98de990"
REGION_FOLLOWUP_TREE = "d442b3fee272d1af4e65c57e241e33a83f62d428"
REGION_FOLLOWUP_STAGE = "opening_region_followup"
POST_CROSSING_STAGE = "opening_post_crossing_fixture"
BLOCK_SNAPSHOT_STAGE = "opening_block_snapshot"
COVERAGE_HORIZON_STAGE = "opening_coverage_horizon"
PATHLESS_RETRY_STAGE = "opening_pathless_retry_pilot"
GOAL_COMMITMENT_STAGE = "goal_commitment_smoke"
GOAL_COMMITMENT_TREE = "a4fd98af4aff1c73933b8437dd72108ab3b67320"
BLOCK_SNAPSHOT_TREE = "3594acf100a0b28f9fad9486ffbae275fe095366"
POST_CROSSING_TREE = "39db06b62bf58db6430af5d4c0cc6e69d7d0f19c"
TRACKING_STAGES = ("opening_execution", "opening_exit_retry", "opening_escape",
                   "opening_recovery_window", REGION_FOLLOWUP_STAGE, POST_CROSSING_STAGE,
                   BLOCK_SNAPSHOT_STAGE, COVERAGE_HORIZON_STAGE, PATHLESS_RETRY_STAGE, *HOLDOUT_STAGES)
RECOVERY_STAGES = ("opening_escape", "opening_recovery_window",
                   REGION_FOLLOWUP_STAGE, POST_CROSSING_STAGE, BLOCK_SNAPSHOT_STAGE,
                   COVERAGE_HORIZON_STAGE, PATHLESS_RETRY_STAGE, *HOLDOUT_STAGES)
PROBE_STAGES = ("opening_probe", "opening_probe_followup", *TRACKING_STAGES)
PROBE_FOLLOWUP_ORIGINAL_PLAN = "d6b322a06cfb8b3bf29e6676bb551fe77ebd0571a0571d9ab2154ba95f729827"
REGION_FOLLOWUP_ORIGINAL_PLAN = "f9c7496c8a852f5dff6215dc6b105fec355c6277b455dc41bc79add0c45627cb"
RECOVERY_WINDOW_ORIGINAL_PLAN = "4878e1f3f4bf656afd939f4e109244df0457244582e7949bdb78b7bb30c5a61f"
GOAL_COMMITMENT_ORIGINAL_PLAN = "45aa2e423bcc0020f864429f4c54b4127d0eb3774c23d78082dd8c07d8b82269"
CURRICULUM_SPAWNS = {
    "offset_pocket": [[-1.65, -4.0, 1.57], [0.0, -4.0, 1.57], [1.65, -4.0, 1.57]],
    "divided_rooms": [[-3.6, -4.15, 1.57], [-1.4, -4.15, 1.57], [2.0, -4.15, 1.57]],
}


def curriculum_schedule():
    layouts = ("offset_pocket", "hu_aligned", "divided_rooms", "hu_layout_c")
    seeds = (62600, 62601, 62602)
    for index, seed in enumerate(seeds):
        for step in range(len(layouts)):
            scene = layouts[(step + index) % len(layouts)]
            spawn = CURRICULUM_SPAWNS.get(scene)
            run = dict(stage="train", seed=seed, episode=17 + step, cue="lidar",
                       rule_cue="lidar", wait_mode="cancel", environment_seed=85500 + 10 * index + step,
                       episode_seed=85600 + 10 * index + step,
                       layout="passage_audit" if spawn else scene, horizon=108,
                       scene=scene if spawn else None, spawn_poses=spawn)
            yield run
    for run in schedule("formal"):
        if run["stage"] == "eval" and run["budget"] in (32, 64):
            budget = 64 if run["budget"] == 32 else 80
            yield dict(run, budget=budget, case_label=f"aligned_{budget}")


def verify_curriculum_spawns(geometries):
    for scene, poses in CURRICULUM_SPAWNS.items():
        geometry = geometries[scene]
        xmin, ymin, xmax, ymax = geometry["arena"]
        for x, y, _ in poses:
            if (min(x - xmin, xmax - x, y - ymin, ymax - y) < 0.4
                    or y >= geometry["wall_y"] - 0.55
                    or any(left - 0.4 <= x <= right + 0.4 and bottom - 0.4 <= y <= top + 0.4
                           for left, bottom, right, top in geometry["obstacles"])):
                raise ValueError(f"Curriculum spawn is obstructed or on the wrong side in {scene}")


def repeat_schedule():
    blocks = [run for run in schedule("formal")
              if run["stage"] == "eval" and run["budget"] == 64]
    for repeat, order in ((1, blocks), (2, reversed(blocks))):
        for run in order:
            yield dict(run, repeat=repeat, case_label=f"repeat_{repeat}")


def opening_probe_schedule(stage):
    if stage in TRACKING_STAGES:
        seeds = (84011, 84000, 84021) if stage in ("opening_recovery_window", REGION_FOLLOWUP_STAGE) else (84011, 84000)
        blocks = {run["environment_seed"]: run for run in schedule("formal")
                  if run["stage"] == "eval" and run["budget"] == 64}
        for index, seed in enumerate(seeds):
            if stage == REGION_FOLLOWUP_STAGE:
                modes = ("off", "on") if index % 2 == 0 else ("on", "off")
                for mode in modes:
                    yield dict(blocks[seed], opening_probe_mode="wait_retry",
                               opening_probe_lookahead_m=0.85, local_tracking_mode="near_goal",
                               wait_retry_mode="post_probe_cooldown", stuck_continuity_mode="attenuated",
                               recovery_motion_mode="displacement", recovery_entry_mode="stop",
                               region_followup_mode=mode, case_label=f"region_{mode}")
                continue
            if stage == "opening_recovery_window":
                modes = ("stop", "clear") if index % 2 == 0 else ("clear", "stop")
                for mode in modes:
                    yield dict(blocks[seed], opening_probe_mode="wait_retry",
                               opening_probe_lookahead_m=0.85, local_tracking_mode="near_goal",
                               wait_retry_mode="post_probe_cooldown", stuck_continuity_mode="attenuated",
                               recovery_motion_mode="displacement", recovery_entry_mode=mode,
                               case_label=f"window_{mode}")
                continue
            if stage == "opening_escape":
                modes = ("shielded", "attenuated") if index == 0 else ("attenuated", "shielded")
                for mode in modes:
                    yield dict(blocks[seed], opening_probe_mode="wait_retry",
                               opening_probe_lookahead_m=0.85, local_tracking_mode="near_goal",
                               wait_retry_mode="post_probe_cooldown", stuck_continuity_mode=mode,
                               recovery_motion_mode="displacement", case_label=f"escape_{mode}")
                continue
            if stage == "opening_exit_retry":
                arms = ("observe", "cooldown") if index == 0 else ("cooldown", "observe")
                for arm in arms:
                    yield dict(blocks[seed], opening_probe_mode="wait_retry",
                               opening_probe_lookahead_m=0.85, local_tracking_mode="near_goal",
                               wait_retry_mode=f"post_probe_{arm}", case_label=f"exit_{arm}")
                continue
            lengths = (2.5, 0.85) if index == 0 else (0.85, 2.5)
            for length in lengths:
                yield dict(blocks[seed], opening_probe_mode="wait_retry",
                           opening_probe_lookahead_m=length, local_tracking_mode="near_goal",
                           case_label="probe_short" if length < 1 else "probe_long")
        return
    followup = stage == "opening_probe_followup"
    seeds = (84000, 84011) if followup else (84000, 84011, 84020, 84021)
    probe_mode = "wait_retry" if followup else "stalled"
    blocks = [run for run in schedule("formal") if run["stage"] == "eval"
              and run["budget"] == 64 and run["environment_seed"] in seeds]
    for index, run in enumerate(blocks):
        modes = ("off", probe_mode) if index % 2 == 0 else (probe_mode, "off")
        for mode in modes:
            yield dict(run, opening_probe_mode=mode, case_label=f"probe_{mode}")


def post_crossing_schedule():
    _, geometries = passage_schedule("formal")
    blocks = {run["environment_seed"]: run for run in schedule("formal")
              if run["stage"] == "eval" and run["budget"] == 64}
    for index, (seed, gate_index) in enumerate(((84011, 1), (84000, 0), (84021, 0))):
        base = blocks[seed]
        geometry = geometries[base["scene"]]
        lo, hi = geometry["openings"][gate_index]
        wall = geometry["wall_y"]
        poses = [[(lo + hi) / 2, wall - 0.9, geometry["spawn_yaw"]],
                 [0.0, geometry["spawn_y"], geometry["spawn_yaw"]],
                 [1.65, geometry["spawn_y"], geometry["spawn_yaw"]]]
        xmin, ymin, xmax, ymax = geometry["arena"]
        for x, y, _ in poses:
            if (min(x - xmin, xmax - x, y - ymin, ymax - y) < 0.3
                    or any(left - 0.3 <= x <= right + 0.3 and bottom - 0.3 <= y <= top + 0.3
                           for left, bottom, right, top in geometry["obstacles"])):
                raise ValueError(f"Fixture pose lacks clearance in {base['scene']}")
        modes = ("off", "fixture") if index % 2 == 0 else ("fixture", "off")
        for mode in modes:
            yield dict(base, horizon=45, spawn_poses=poses, region_fixture_gate_y=wall,
                       opening_probe_mode="off", opening_probe_lookahead_m=0.85,
                       local_tracking_mode="near_goal", stuck_continuity_mode="attenuated",
                       recovery_motion_mode="displacement", recovery_entry_mode="stop",
                       region_followup_mode=mode, case_label=f"post_crossing_{mode}")


def schedule(stage):
    if stage == GOAL_COMMITMENT_STAGE:
        for label, window in (("no_commitment", 0.0), ("commitment", 2.25)):
            common = dict(seed=62601, cue="lidar", rule_cue="lidar", wait_mode="cancel",
                          case_label=label, goal_commitment_s=window)
            yield dict(common, stage="train", episode=17, environment_seed=88401,
                       episode_seed=88421, layout="hu_layout_c", horizon=108)
        for label, window in (("commitment", 2.25), ("no_commitment", 0.0)):
            yield dict(stage="eval", seed=62601, cue="lidar", rule_cue="lidar", wait_mode="cancel",
                       case_label=label, goal_commitment_s=window, strategy="plain",
                       environment_seed=88501, layout="passage_audit", scene="offset_switchback",
                       horizon=120, budget=68)
        return
    if stage == "curriculum":
        yield from curriculum_schedule()
        return
    if stage == "repeat64":
        yield from repeat_schedule()
        return
    if stage in HOLDOUT_STAGES:
        yield from cooldown_schedule(stage)
        return
    if stage == PATHLESS_RETRY_STAGE:
        base = next(run for run in schedule(COVERAGE_HORIZON_STAGE)
                    if run["environment_seed"] == 84021)
        yield dict(base, unreachable_frontier_mode="cooldown", case_label="coverage_300s_cooldown")
        return
    if stage == COVERAGE_HORIZON_STAGE:
        for run in schedule(REGION_FOLLOWUP_STAGE):
            if run["region_followup_mode"] == "off":
                base = {key: value for key, value in run.items() if key != "region_followup_mode"}
                yield dict(base, horizon=300, case_label="coverage_300s")
        return
    if stage == BLOCK_SNAPSHOT_STAGE:
        base = next(run for run in schedule(REGION_FOLLOWUP_STAGE)
                    if run["environment_seed"] == 84011 and run["region_followup_mode"] == "off")
        base = {key: value for key, value in base.items() if key != "region_followup_mode"}
        for repeat in (1, 2):
            yield dict(base, repeat=repeat, case_label=f"block_capture_{repeat}")
        return
    if stage == POST_CROSSING_STAGE:
        yield from post_crossing_schedule()
        return
    if stage in PROBE_STAGES:
        yield from opening_probe_schedule(stage)
        return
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


def preserve_audit_revision(output, expected):
    plan_path = output / "experiment_manifest.json"
    prior, audit_script, reason = {
        "opening_probe_followup": (
            PROBE_FOLLOWUP_ORIGINAL_PLAN, "audit_opening_probe.py",
            "Copy the read-only scan map before replay and validate the finished attempt in place."),
        "opening_recovery_window": (
            RECOVERY_WINDOW_ORIGINAL_PLAN, "audit_recovery_displacement.py",
            "Read simulation-stamped recovery commands from the combined ROS launch log."),
        REGION_FOLLOWUP_STAGE: (
            REGION_FOLLOWUP_ORIGINAL_PLAN, "audit_waypoint_visibility.py",
            "Replay region follow-up goals with their configured short lookahead."),
        GOAL_COMMITMENT_STAGE: (
            GOAL_COMMITMENT_ORIGINAL_PLAN, "audit_goal_commitment.py",
            "Validate the WAIT mask while allowing selection of the current frontier."),
    }[expected["stage"]]
    if digest(plan_path) != prior:
        raise ValueError("Audit recovery requires the original frozen plan")
    plan = json.loads(plan_path.read_text())
    original_scripts = plan["inputs"].pop("scripts")
    revised_scripts = expected["inputs"]["scripts"]
    expected_without_scripts = dict(expected, inputs={
        name: value for name, value in expected["inputs"].items() if name != "scripts"})
    changed = {name for name in original_scripts if original_scripts[name] != revised_scripts.get(name)}
    allowed_changes = {"run_wait_aligned_training.py", audit_script}
    if expected["stage"] == GOAL_COMMITMENT_STAGE:
        allowed_changes.add("run_wait_margin_study.py")
    secondary = expected["stage"] == REGION_FOLLOWUP_STAGE and "audit_region_followup.py" in changed
    if secondary:
        allowed_changes.add("audit_region_followup.py")
    if (plan != expected_without_scripts or original_scripts.keys() != revised_scripts.keys()
            or changed != allowed_changes):
        raise ValueError("Audit recovery cannot change runtime settings or other scripts")
    revisions = dict(original_plan_sha256=prior, reason=reason,
                     revised_scripts={name: revised_scripts[name] for name in sorted(changed)})
    first_revision = output / "audit_revision_manifest.json"
    if secondary:
        first = json.loads(first_revision.read_text())
        if (first["original_plan_sha256"] != prior
                or first["revised_scripts"][audit_script] != revised_scripts[audit_script]):
            raise ValueError("Region audit must retain the original waypoint replay revision")
        revisions.update(previous_audit_revision_sha256=digest(first_revision),
                         reason="Use the coordinator's recorded displacement threshold for region triggers.")
        preserve_json(output / "region_audit_revision_manifest.json", revisions)
    else:
        preserve_json(first_revision, revisions)


def recover_probe_attempt(run, plan, package, rgb, output, checkpoint, configure, audit):
    name = run_name(run)
    marker = output / f"{name}.complete.json"
    if marker.exists():
        return
    complete = []
    for directory in output.glob(f"{name}.*"):
        status = directory / "exit_status.txt"
        if status.is_file() and status.read_text().strip() == "0":
            complete.append(directory)
    if not complete:
        return
    if len(complete) != 1:
        raise ValueError(f"Multiple finished attempts for {name}")
    directory, = complete
    result = verify_trial(directory, run, plan, package, rgb, checkpoint, digest(checkpoint), configure)
    result.update(audit(run, directory))
    preserve_json(marker, dict(directory=directory.name, result=result))
    print(f"RECOVERED {name} from completed simulation at {directory}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("smoke", "formal", "curriculum", "repeat64", GOAL_COMMITMENT_STAGE, *PROBE_STAGES))
    parser.add_argument("ros_project", type=Path)
    parser.add_argument("parent_output", type=Path,
                        help="Archived 32-update baseline, or completed 64-update run for continuation or retests")
    parser.add_argument("rgb", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--audit-only", action="store_true")
    parser.add_argument("--plan-only", action="store_true")
    parser.add_argument("--recover-audit", "--recover-probe-audit", action="store_true",
                        help="resume a frozen experiment using its documented audit correction")
    args = parser.parse_args()
    if args.recover_audit and args.stage not in (
            "opening_probe_followup", "opening_recovery_window", REGION_FOLLOWUP_STAGE, GOAL_COMMITMENT_STAGE):
        parser.error("--recover-audit requires a study with a documented audit correction")
    project, parent_output, rgb, output = (p.resolve() for p in (
        args.ros_project, args.parent_output, args.rgb, args.output))
    package = project / "turtlebot_ddpg"
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    tree = subprocess.check_output(["git", "-C", str(project), "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", str(project), "diff", "--quiet", "--",
                    "turtlebot_ddpg", "turtlebot3_description", "laser_filters"], check=True)
    expected_tree = {"opening_probe": OPENING_PROBE_SOURCE_TREE,
                     "opening_probe_followup": OPENING_PROBE_FOLLOWUP_TREE,
                     "opening_execution": OPENING_EXECUTION_TREE,
                     "opening_exit_retry": POST_PROBE_RETRY_TREE,
                     "opening_escape": ATTENUATED_STALL_TREE,
                     "opening_recovery_window": RECOVERY_WINDOW_TREE,
                     REGION_FOLLOWUP_STAGE: REGION_FOLLOWUP_TREE,
                     POST_CROSSING_STAGE: POST_CROSSING_TREE,
                     BLOCK_SNAPSHOT_STAGE: BLOCK_SNAPSHOT_TREE,
                     COVERAGE_HORIZON_STAGE: BLOCK_SNAPSHOT_TREE,
                     PATHLESS_RETRY_STAGE: BLOCK_SNAPSHOT_TREE,
                     GOAL_COMMITMENT_STAGE: GOAL_COMMITMENT_TREE,
                     **dict.fromkeys(HOLDOUT_STAGES, BLOCK_SNAPSHOT_TREE)}.get(args.stage, SOURCE_TREE)
    if Path(found).resolve() != package or tree != expected_tree:
        raise ValueError("Use the ROS workspace matching the published source fingerprint")

    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    runs = list(schedule(args.stage))
    _, geometries = passage_schedule("formal")
    if args.stage in HOLDOUT_STAGES:
        geometries.update(cooldown_geometries())
    curriculum = args.stage == "curriculum"
    use_aligned_parent = curriculum or args.stage in ("repeat64", GOAL_COMMITMENT_STAGE, *PROBE_STAGES)
    if use_aligned_parent:
        parent_manifest = parent_output / "experiment_manifest.json"
        if (digest(parent_manifest) != CURRICULUM_PARENT_SHA256
                or len(csv_rows(parent_output / "evaluation_runs.csv")) != 18):
            raise ValueError("This stage requires the audited 64-update parent experiment")
    if curriculum:
        _, route_geometries = route_schedule("formal")
        geometries["divided_rooms"] = route_geometries["divided_rooms"]
        verify_curriculum_spawns(geometries)
    baselines = {}
    for seed in {run["seed"] for run in runs}:
        marker = parent_output / f"train_{seed}_lidar_episode_016.complete.json"
        record = json.loads(marker.read_text())
        path = parent_output / record["directory"] / "endpoint.pt"
        if digest(path) != record["result"]["endpoint_sha256"] or (
                use_aligned_parent and record["result"]["updates"] != 64):
            raise ValueError(f"Parent checkpoint fingerprint or budget differs: {path}")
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
        if "goal_commitment_s" in run:
            overrides["goal_commitment_s"] = run["goal_commitment_s"]
        if "opening_probe_mode" in run:
            overrides["opening_probe_mode"] = run["opening_probe_mode"]
        if "opening_probe_lookahead_m" in run:
            overrides.update(opening_probe_lookahead_m=run["opening_probe_lookahead_m"],
                             local_tracking_trace_dir=directory / "local_tracking")
        if "wait_retry_mode" in run:
            overrides["wait_retry_mode"] = run["wait_retry_mode"]
        if "unreachable_frontier_mode" in run:
            overrides["unreachable_frontier_mode"] = run["unreachable_frontier_mode"]
        if "stuck_continuity_mode" in run:
            overrides.update(stuck_continuity_mode=run["stuck_continuity_mode"],
                             recovery_motion_mode=run["recovery_motion_mode"])
        if "recovery_entry_mode" in run:
            overrides["recovery_entry_mode"] = run["recovery_entry_mode"]
        if "region_followup_mode" in run:
            overrides["region_followup_mode"] = run["region_followup_mode"]
        if "region_fixture_gate_y" in run:
            overrides["region_fixture_gate_y"] = run["region_fixture_gate_y"]
        if run.get("scene"):
            path, reference = worlds[run["scene"]]
            geometry = geometries[run["scene"]]
            overrides.update(world_name=path, reference_obstacles_path=reference)
            if run["stage"] == "eval":
                overrides["network_action_trace_path"] = directory / "actions.jsonl"
            poses = run.get("spawn_poses") or [
                (x, geometry["spawn_y"], geometry["spawn_yaw"]) for x in (-1.65, 0.0, 1.65)]
            for i, (x, y, yaw) in enumerate(poses, 1):
                overrides.update({f"robot{i}_x": x, f"robot{i}_y": y, f"robot{i}_yaw": yaw})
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
            if run.get("spawn_poses"):
                positions = json.loads(metrics[0]["robot_positions_json"])
                if not header["reference_mask_override"] or any(
                        math.dist(positions[robot], pose[:2]) > 0.5
                        for robot, pose in zip(ROBOTS, run["spawn_poses"])):
                    raise ValueError(f"Curriculum spawn or reference map differs in {directory}")
        logs = {name: node_log(directory, name + "_explorer") for name in ROBOTS}
        if any(f"[{name}] safety shield: enabled=True" not in log for name, log in logs.items()):
            raise ValueError(f"Missing runtime safety shield in {directory}")
        detail = audit_decisions(run, directory, logs)
        if training:
            detail["last_update_coverage_pct"] = float(rewards[-1]["coverage_pct"])
        else:
            detail.update(verify_actions(run, directory), **crossing_audit(metrics, geometries[run["scene"]]))
        if "goal_commitment_s" in run:
            from audit_goal_commitment import audit_goal_commitment

            detail.update(audit_goal_commitment(run, trace, directory))
        if "opening_probe_mode" in run:
            from audit_opening_probe import audit_probes

            detail.update(audit_probes(run, trace, directory))
        if "opening_probe_lookahead_m" in run:
            from audit_local_tracking import audit_tracking

            detail.update(audit_tracking(run, logs, directory))
        if "wait_retry_mode" in run:
            from audit_wait_retry import audit_wait_retry

            detail.update(audit_wait_retry(run, trace, directory))
        if "stuck_continuity_mode" in run:
            from audit_recovery_displacement import audit_displacement
            from audit_shield_stall import audit_shield_stalls

            detail.update(audit_shield_stalls(run, trace, logs, directory))
            detail.update(audit_displacement(run, trace, metrics, logs, directory))
        if args.stage in (BLOCK_SNAPSHOT_STAGE, COVERAGE_HORIZON_STAGE, PATHLESS_RETRY_STAGE, *HOLDOUT_STAGES):
            from replay_blocked_opening_probes import audit_blocked_maps

            detail.update(audit_blocked_maps(trace, directory))
        if "unreachable_frontier_mode" in run:
            from audit_unreachable_frontiers import audit_unreachable_frontiers

            detail.update(audit_unreachable_frontiers(run, trace, directory))
        if "region_followup_mode" in run:
            from audit_region_followup import audit_region_followup

            detail.update(audit_region_followup(run, trace, metrics, directory))
        return detail

    output.mkdir(parents=True, exist_ok=True)
    with ExitStack() as locks:
        lock_paths = [output / ".experiment.lock"]
        if not args.plan_only:
            lock_paths.append(Path.home() / ".vision_gazebo_experiment.lock")
        for path in lock_paths:
            lock = locks.enter_context(path.open("a"))
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        scenes = {run["scene"] for run in runs if run.get("scene")}
        worlds = {scene: create_world(scene, geometries[scene], output) for scene in sorted(scenes)}
        if use_aligned_parent:
            prior_inputs = json.loads(parent_manifest.read_text())["inputs"]
            ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
            prior_worlds = prior_inputs["runtime_worlds"]
            expected_worlds = scenes if args.stage not in HOLDOUT_STAGES else scenes & prior_worlds.keys()
            if (digest(rgb) != prior_inputs["rgb"] or digest(ddpg) != prior_inputs["ddpg"]
                    or any([digest(p) for p in worlds[scene]] != prior_worlds[scene]
                           for scene in expected_worlds)):
                raise ValueError("This stage must preserve the audited low-level model and evaluation worlds")
        parent_details = {"parent_manifest_sha256": CURRICULUM_PARENT_SHA256} if use_aligned_parent else {}
        audited_scripts = (Path(__file__).name, "run_matched_vision_training.py",
                           "run_policy_goal_retention.py", "run_wait_margin_study.py")
        if args.stage == GOAL_COMMITMENT_STAGE:
            audited_scripts += ("audit_goal_commitment.py",)
        if args.stage in PROBE_STAGES:
            audited_scripts += ("audit_opening_probe.py", "audit_waypoint_visibility.py")
        if args.stage in TRACKING_STAGES:
            audited_scripts += ("audit_local_tracking.py",)
        if args.stage == "opening_exit_retry" or args.stage in RECOVERY_STAGES:
            audited_scripts += ("audit_wait_retry.py",)
        if args.stage in RECOVERY_STAGES:
            audited_scripts += ("audit_shield_stall.py", "audit_recovery_displacement.py")
        if args.stage in (REGION_FOLLOWUP_STAGE, POST_CROSSING_STAGE):
            audited_scripts += ("audit_region_followup.py",)
        if args.stage in (BLOCK_SNAPSHOT_STAGE, COVERAGE_HORIZON_STAGE, PATHLESS_RETRY_STAGE, *HOLDOUT_STAGES):
            audited_scripts += ("replay_blocked_opening_probes.py",)
        if args.stage in (PATHLESS_RETRY_STAGE, *HOLDOUT_STAGES):
            audited_scripts += ("audit_unreachable_frontiers.py",)
        if args.stage in HOLDOUT_STAGES:
            audited_scripts += ("cooldown_holdout_plan.py",)
            audited_scripts += ("run_dynamic_passage_study.py",)
        manifest = dict(
            stage=args.stage, source_tree=tree, plan=PLAN, runs=runs, **parent_details,
            inputs=dict(rgb=digest(rgb),
                        ddpg=digest(package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"),
                        legacy={str(seed): digest(path) for seed, path in sorted(baselines.items())},
                        runtime_worlds={scene: [digest(p) for p in files] for scene, files in worlds.items()},
                        training_worlds={layout: digest(package / "worlds" / f"{layout}_arena.world")
                                         for layout in TRAIN_MAPS},
                        scripts={name: digest(Path(__file__).with_name(name))
                                 for name in audited_scripts}))
        if args.recover_audit:
            preserve_audit_revision(output, manifest)
        else:
            preserve_json(output / "experiment_manifest.json", manifest)
        if args.plan_only:
            return

        history = {(run["seed"], run.get("goal_commitment_s"), 64): baselines[run["seed"]]
                   for run in runs} if use_aligned_parent else {}
        training, evaluation = [], []
        for run in runs:
            seed = run["seed"]
            is_training = run["stage"] == "train"
            parent_updates = (run["episode"] - 1) * PLAN["updates_per_episode"] if is_training else run["budget"]
            lineage = (seed, run.get("goal_commitment_s"))
            parent = (history.get((*lineage, parent_updates)) if is_training
                      else baselines[seed] if parent_updates == 0 else history[(*lineage, parent_updates)])
            if is_training and parent_updates and parent is None:
                raise ValueError("Missing accepted predecessor checkpoint")
            if ((args.recover_audit and not args.audit_only) or
                    (args.stage in (*TRACKING_STAGES, GOAL_COMMITMENT_STAGE) and not args.audit_only)):
                recover_probe_attempt(run, PLAN, package, rgb, output, parent, configure, audit)
            result, directory = trial(run, PLAN, package, rgb, output, parent,
                                      configure=configure, audit=audit, audit_only=args.audit_only)
            if is_training:
                if parent is not None:
                    fingerprint = load_endpoint(parent, seed, parent_updates, PLAN["rollout_steps"])
                    if result["input_weights_sha256"] != fingerprint:
                        raise ValueError(f"Trainer loaded different weights in {directory}")
                history[(*lineage, result["updates"])] = directory / "endpoint.pt"
                training.append(result)
            else:
                evaluation.append(result)
        if args.stage == "smoke" and any(not sum(r["waypoint_retires_received"] for r in phase)
                                         for phase in (training, evaluation)):
            raise ValueError("Smoke test did not observe retired waypoints in both phases")
        for scene in {row["scene"] for row in evaluation}:
            if len({row["coverage_mask_sha256"] for row in evaluation if row["scene"] == scene}) != 1:
                raise ValueError(f"Reference masks differ for {scene}")
        if training:
            write_csv(output / "training_runs.csv", training)
        write_csv(output / "evaluation_runs.csv", evaluation)


if __name__ == "__main__":
    main()
