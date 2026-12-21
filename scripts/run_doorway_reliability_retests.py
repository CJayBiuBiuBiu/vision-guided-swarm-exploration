"""Repeat the six paired doorway layouts with the repaired shared controller."""

import argparse
import fcntl
from pathlib import Path
import subprocess
import sys

from run_clearance_study import digest, preserve_json
from run_doorway_failure_comparison import archived_schedule, audit_repair
from run_matched_vision_training import trial, write_csv
from run_policy_goal_retention import read_json_lines
from run_scan_backed_doorway_study import audit_opportunity_starts
from run_visual_causal_study import DDPG_SHA
from run_wait_aligned_training import PLAN, recover_probe_attempt


SOURCE_TREE = "5cc52891d7125c4a0ec71654509f0efb20d53af1"
FINE_TREE = "4a20ac892bffa525102acf211326c96ace099d8c"
OPPORTUNITY_TREE = "704c434ecb0533d9d01463e450722876bcb0dedf"
GUARDED_OPPORTUNITY_TREE = "4d67693c8930b88448ebe70a4a69e9a3d78bb630"
RGB_PREVIEW_TREE = "d8ee767737d65fa2a0c47c5dccdd0d85e7fe7846"
RGB_STEP_TREE = "d46704d956f74a9f39fba96a5b9a986c9a094432"
SEEDS = (89822, 89823, 89820, 89821, 89824, 89825)


def audit_retest(run, directory, geometry):
    result = audit_repair(run, directory, geometry)
    events = read_json_lines(directory / "decisions.jsonl")
    result.update(
        clearance_holds=sum(e["event"] == "door_clearance_hold" for e in events),
        clearance_resumes=sum(e["event"] == "door_clearance_resumed" for e in events),
        lane_changes=sum(e["event"] == "door_lane_recentred" for e in events),
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("project", "archive", "output"):
        parser.add_argument(name, type=Path)
    revision = parser.add_mutually_exclusive_group()
    revision.add_argument("--fine", action="store_true")
    revision.add_argument("--opportunities", action="store_true")
    revision.add_argument("--guarded-opportunities", action="store_true")
    revision.add_argument("--rgb-preview", action="store_true")
    revision.add_argument("--camera-step", action="store_true")
    parser.add_argument("--focus-only", action="store_true")
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument("--plan-only", action="store_true")
    flags.add_argument("--audit-only", action="store_true")
    args = parser.parse_args()
    if args.focus_only and not (args.guarded_opportunities or args.rgb_preview or args.camera_step):
        parser.error("The focus retest requires the guarded or RGB preview revision")
    project, archive, output = map(Path.resolve, (args.project, args.archive, args.output))
    package = project / "turtlebot_ddpg"
    tree = subprocess.check_output(["git", "-C", project, "write-tree"], text=True).strip()
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    subprocess.run(["git", "-C", project, "diff", "--quiet", "--", "turtlebot_ddpg",
                    "turtlebot3_description", "laser_filters"], check=True)
    ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
    previews = args.rgb_preview or args.camera_step
    guarded = args.guarded_opportunities or previews
    opportunities = args.opportunities or guarded
    fine_clearance = args.fine or opportunities
    if args.camera_step:
        expected_tree, purpose = RGB_STEP_TREE, "rgb_observation_step_retest"
    elif args.rgb_preview:
        expected_tree, purpose = RGB_PREVIEW_TREE, "rgb_preview_doorway_retest"
    elif args.guarded_opportunities:
        expected_tree, purpose = GUARDED_OPPORTUNITY_TREE, "forward_doorway_retest"
    elif args.opportunities:
        expected_tree, purpose = OPPORTUNITY_TREE, "doorway_opportunity_retest"
    elif args.fine:
        expected_tree, purpose = FINE_TREE, "fine_clearance_retest"
    else:
        expected_tree, purpose = SOURCE_TREE, "matched_repair_retest"
    if tree != expected_tree or Path(found).resolve() != package or digest(ddpg) != DDPG_SHA:
        raise ValueError("Use the sourced doorway checkout and archived DDPG checkpoint")
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))

    if previews:
        seeds = (89820, 89822, 89823, 89821, 89824, 89825)
    else:
        seeds = (89823, 89822, 89820, 89821, 89824, 89825) if args.fine else SEEDS
    archived, evidence = archived_schedule(archive, seeds)
    cases = [case for seed in seeds for case in sorted(
        (archived[seed, arm] for arm in ("lidar", "registered")), key=lambda case: case[0]["order"])]
    for run, opts, geometry in cases:
        evidence[run["scene"]] = dict(geometry=geometry, world_hash=digest(Path(opts["world_name"])),
                                      mask_hash=digest(Path(opts["reference_obstacles_path"])))
    frozen = ("run_doorway_failure_comparison.py", "run_scan_backed_doorway_study.py",
              "run_two_stage_doorway_validation.py", "run_matched_vision_training.py",
              "report_reserved_doorway_study.py", Path(__file__).name)
    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        preserve_json(output / "experiment_manifest.json", dict(
            stage="reserved", purpose=purpose, source_tree=tree,
            runs=[run for run, _, _ in cases], historical_and_world_inputs=evidence,
            scripts={name: digest(Path(__file__).with_name(name)) for name in frozen}))
        if args.plan_only:
            return

        def configure(run, plan, package, rgb, directory, actor):
            _, opts, _ = archived[run["environment_seed"], run["case_label"]]
            launch = dict(opts, metrics_path=directory / "metrics.csv",
                          frontier_trace_path=directory / "decisions.jsonl",
                          network_action_trace_path=directory / "actions.jsonl",
                          local_tracking_trace_dir=directory / "local_tracking")
            if fine_clearance:
                launch["doorway_fine_clearance"] = "true"
            if opportunities:
                launch["doorway_opportunities"] = "true"
            if previews:
                launch["doorway_rgb_preview"] = "true"
            if args.camera_step:
                launch["doorway_camera_step"] = "true"
            return [f"{key}:={value}" for key, value in launch.items()]

        def verify(run, directory):
            _, _, geometry = archived[run["environment_seed"], run["case_label"]]
            result = audit_retest(run, directory, geometry)
            if fine_clearance:
                events = read_json_lines(directory / "decisions.jsonl")
                if not events[0].get("doorway_fine_clearance"):
                    raise ValueError(f"Missing fine clearance in {directory}")
                result["audited_refined_waypoints"] = sum(
                    e["event"] == "door_cross_waypoint" and "refined_scans" in e for e in events)
                if opportunities:
                    if (not events[0].get("doorway_opportunities")
                            or bool(events[0].get("doorway_forward_opportunities")) != guarded):
                        raise ValueError(f"Unexpected doorway opportunity settings in {directory}")
                    result["audited_opportunities"] = audit_opportunity_starts(events, geometry)
            if previews:
                if not events[0].get("doorway_rgb_preview"):
                    raise ValueError(f"Missing RGB doorway preview setting in {directory}")
                result["doorway_previews"] = sum(e["event"] == "door_preview_start" for e in events)
                result["doorway_preview_redirects"] = sum(
                    e["event"] == "door_preview_end" and e["result"] == "redirected" for e in events)
            if args.camera_step:
                if not events[0].get("doorway_camera_step"):
                    raise ValueError(f"Missing camera observation step setting in {directory}")
                result["camera_observation_steps"] = sum(e["event"] == "door_camera_step_start" for e in events)
                result["camera_steps_with_door"] = sum(
                    e["event"] == "door_camera_step_end" and e["result"] == "door_selected" for e in events)
            return result

        results = []
        selected_cases = cases[:4] if args.focus_only else cases
        for run, opts, _ in selected_cases:
            actor, rgb = Path(opts["mappo_checkpoint"]), Path(opts["learned_vision_checkpoint"])
            if not args.audit_only:
                recover_probe_attempt(run, PLAN, package, rgb, output, actor, configure, verify)
            result, _ = trial(run, PLAN, package, rgb, output, actor, configure=configure,
                              audit=verify, audit_only=args.audit_only)
            results.append(result)
        write_csv(output / ("focused_evaluation_runs.csv" if args.focus_only else "evaluation_runs.csv"),
                  results)


if __name__ == "__main__":
    main()
