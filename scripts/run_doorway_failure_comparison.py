"""Replay three doorway failures, then evaluate a fresh paired set."""

import argparse
import fcntl
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import create_world
from run_matched_vision_training import trial, write_csv
from run_policy_goal_retention import read_json_lines
from run_scan_backed_doorway_study import audit_run, reserved_geometry
from run_visual_causal_study import DDPG_SHA
from run_wait_aligned_training import PLAN, recover_probe_attempt


SOURCE_TREE = "f1a404fe6970f97556fa297554ede259fcc6277a"
FAILURE_SEEDS = (89761, 89762, 89764)


def archived_schedule(archive, seeds=FAILURE_SEEDS):
    manifest_path = archive / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    if manifest["stage"] != "reserved":
        raise ValueError("Use the audited parent comparison")
    models = manifest["historical_and_world_inputs"]["smoke_door"]["models"]
    cases, launches = {}, {}
    for seed in seeds:
        for arm in ("registered", "lidar"):
            run, = [r for r in manifest["runs"] if r["environment_seed"] == seed and r["case_label"] == arm]
            result = json.loads((archive / f"eval_{run['seed']}_{arm}_{seed}.complete.json").read_text())
            source = archive / result["directory"] / "inputs.json"
            inputs = json.loads(source.read_text())
            world = manifest["historical_and_world_inputs"][run["scene"]]
            args = dict(arg.split(":=", 1) for arg in inputs["launch_arguments"])
            if (inputs["run"] != run or result["result"]["checkpoint_sha256"] != models["actor"]
                    or digest(Path(args["world_name"])) != world["world_hash"]
                    or digest(Path(args["reference_obstacles_path"])) != world["mask_hash"]
                    or digest(Path(args["mappo_checkpoint"])) != models["actor"]
                    or digest(Path(args["learned_vision_checkpoint"])) != models["rgb"]):
                raise ValueError(f"Archived launch inputs differ in {source}")
            cases[seed, arm] = run, args, world["geometry"]
            launches[f"{seed}_{arm}"] = digest(source)
    return cases, dict(parent_manifest_sha256=digest(manifest_path), launches=launches,
                       smoke_door=dict(models=models))


def fresh_geometry(index):
    base = reserved_geometry(index)
    wall = (-0.88, 0.33, -0.23, 0.79, -0.57, 0.45)[index]
    centres = [(-1.56, 1.89), (-2.12, 1.42), (-1.38, 1.98),
               (-2.04, 1.58), (-1.73, 2.18), (-2.20, 1.47)][index]
    widths = [(1.10, 0.91), (1.18, 1.29), (0.98, 1.18),
              (1.16, 0.92), (1.22, 1.04), (0.88, 1.27)][index]
    gates = [[x - w / 2, x + w / 2] for x, w in zip(centres, widths)]
    low, _, high, _ = base["arena"]
    edges = [low, *[x for gate in gates for x in gate], high]
    obstacles = [[edges[i], wall - .10, edges[i + 1], wall + .10] for i in (0, 2, 4)]
    blocked = (1, None, 0, None, 1, 0)[index]
    if blocked is not None:
        left, right = gates[blocked]
        obstacles.append([left - .04, wall - 1.02, right + .04, wall - .85])
    return dict(base, wall_y=wall, openings=gates, obstacles=obstacles, blocked_exit=blocked,
                spawn_y=4.2, spawn_yaw=-math.pi / 2 + (index - 2) * .027)


def replay_mechanisms(archive):
    """Recheck the diagnosed turn and mapped standoff on their recorded inputs."""
    from doorway_traversal import approach_plan, entry_turn
    from exploration_coordinator import Coordinator, GRID_RES, astar_grid, configure_world
    from passage_information import restore_map
    from waypoint_visibility import passage_clearance_grid

    def recorded_events(seed):
        marker = archive / f"eval_62600_registered_{seed}.complete.json"
        path = archive / json.loads(marker.read_text())["directory"]
        return path, read_json_lines(path / "decisions.jsonl")

    turn_path, turn_trace = recorded_events(89762)
    crossing, = [e for e in turn_trace if e["event"] == "door_cross_begin"
                 and e["robot"] == "robot3" and e["goal_id"] == 15]
    tracking_path = turn_path / "local_tracking" / "robot3.jsonl"
    turn = next(e for e in read_json_lines(tracking_path)
                if crossing["elapsed_sim_s"] <= e["sim_s"] <= crossing["elapsed_sim_s"] + 1
                and e["source"] == "passage_track" and e["requested_mps"] == 0
                and abs(e["bearing_rad"]) > 1 and e["min_laser_m"] >= 0.35)
    origin = np.asarray(turn["xy"])
    waypoint = np.asarray(turn["target_xy"])
    yaw = math.atan2(*(waypoint - origin)[::-1]) - turn["bearing_rad"]
    rotation = entry_turn(origin, waypoint, yaw)
    if rotation is None or entry_turn(origin, waypoint, rotation) is not None:
        raise ValueError("The recorded crossing needs an explicit stationary turn")

    path, approach_trace = recorded_events(89764)
    started, = [e for e in approach_trace if e["event"] == "door_attempt_start"
                and e["robot"] == "robot2" and e["visual_redirect"]]
    lost, = [e for e in approach_trace if e["event"] == "passage_approach_waypoint"
             and e["robot"] == "robot2" and e["goal_id"] == started["goal_id"] and e["published_xy"] is None]
    configure_world("passage_audit")
    planner = Coordinator.__new__(Coordinator)
    grid, _, _ = restore_map(lost["map"])
    xs = -4.8 + (np.arange(grid.shape[1]) + .5) * GRID_RES
    ys = -5.0 + (np.arange(grid.shape[0]) + .5) * GRID_RES
    start = planner._cell_index(*lost["origin_xy"])
    end = planner._cell_index(*lost["goal_xy"])
    padded = passage_clearance_grid(grid, start)
    if padded[end[1], end[0]] != 2:
        raise ValueError("The recorded approach is expected to be inside updated padding")
    alternate = approach_plan(padded, xs, ys, start, np.asarray(started["gate_xy"]),
                              np.asarray(started["normal"]), planner._cell_index, astar_grid, GRID_RES)
    if alternate is None:
        raise ValueError("The blocked approach has no known padded recovery route")
    return dict(rotation_rad=rotation, tracking_sha256=digest(tracking_path),
                replacement_approach_xy=alternate[0].tolist(), original_approach_trace_sha256=digest(
                    path / "decisions.jsonl"))


def require_retests(output, archive):
    record = json.loads((output / "experiment_manifest.json").read_text())
    if (record["stage"] != "retests" or record["source_tree"] != SOURCE_TREE
            or {run["environment_seed"] for run in record["runs"]} != set(FAILURE_SEEDS)):
        raise ValueError("The repaired controller must complete all three matched retests")
    verified = []
    for run in record["runs"]:
        seed = run["environment_seed"]
        marker = output / f"eval_{run['seed']}_registered_{seed}.complete.json"
        result = json.loads(marker.read_text())["result"]
        if any(result[key] != value for key, value in run.items()):
            raise ValueError(f"Unexpected diagnostic fingerprint in {marker}")
        verified.append(result)
    missed, = [run for run in verified if run["environment_seed"] == 89761]
    if missed["first_crossing_s"] is None:
        raise ValueError("The formerly missed layout still has no verified crossing")
    mechanisms = replay_mechanisms(archive)
    return dict(retest_manifest_sha256=digest(output / "experiment_manifest.json"),
                crossings={str(row["environment_seed"]): row["first_crossing_s"] for row in verified},
                confirmed_visual_crossings=sum(row["verified_visual_crossings"] for row in verified),
                recorded_failure_replays=mechanisms)


def audit_repair(run, directory, geometry):
    result = audit_run(run, directory, geometry)
    events = read_json_lines(directory / "decisions.jsonl")
    result["entry_alignment_turns"] = sum(e["event"] == "door_alignment_turn" for e in events)
    result["approach_replans"] = sum(e["event"] == "door_approach_replanned" for e in events)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("retests", "reserved"))
    for name in ("project", "archive", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--retests", type=Path)
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument("--plan-only", action="store_true")
    flags.add_argument("--audit-only", action="store_true")
    args = parser.parse_args()
    project, archive, output = map(Path.resolve, (args.project, args.archive, args.output))
    if args.stage == "reserved" and args.retests is None:
        parser.error("supply the matched retest directory")
    package = project / "turtlebot_ddpg"
    ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
    tree = subprocess.check_output(["git", "-C", project, "write-tree"], text=True).strip()
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    subprocess.run(["git", "-C", project, "diff", "--quiet", "--", "turtlebot_ddpg",
                    "turtlebot3_description", "laser_filters"], check=True)
    if tree != SOURCE_TREE or Path(found).resolve() != package or digest(ddpg) != DDPG_SHA:
        raise ValueError("Use the sourced patch 53 checkout and archived DDPG checkpoint")
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    archived, evidence = archived_schedule(archive)
    if args.stage == "reserved":
        evidence["repair_evidence"] = require_retests(args.retests, archive)
    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.stage == "retests":
            cases = {key: case for key, case in archived.items() if key[1] == "registered"}
        else:
            cases = {}
            for index in range(6):
                seed = 89820 + index
                scene = f"fresh_door_{index:02}"
                geometry = fresh_geometry(index)
                world, mask = create_world(scene, geometry, output)
                evidence[scene] = dict(geometry=geometry, world_hash=digest(world), mask_hash=digest(mask))
                order = ("lidar", "registered") if index % 2 == 0 else ("registered", "lidar")
                for i, arm in enumerate(order, 1):
                    reference, opts, _ = archived[FAILURE_SEEDS[0], arm]
                    run = dict(reference, scene=scene, environment_seed=seed, order=i)
                    launch = dict(opts, world_name=world, reference_obstacles_path=mask,
                                  experiment_seed=seed, gazebo_seed=seed)
                    for n, x in enumerate((-1.65, 0, 1.65), 1):
                        launch.update({f"robot{n}_x": x, f"robot{n}_y": geometry["spawn_y"],
                                       f"robot{n}_yaw": geometry["spawn_yaw"]})
                    cases[seed, arm] = run, launch, geometry
        frozen = ("run_scan_backed_doorway_study.py", "run_two_stage_doorway_validation.py",
                  "run_matched_vision_training.py", "report_visual_door_pairs.py", Path(__file__).name)
        preserve_json(output / "experiment_manifest.json", dict(
            stage=args.stage, source_tree=tree, runs=[run for run, _, _ in cases.values()],
            historical_and_world_inputs=evidence,
            scripts={name: digest(Path(__file__).with_name(name)) for name in frozen}))
        if args.plan_only:
            return

        def configure(run, plan, package, rgb, directory, actor):
            _, opts, _ = cases[run["environment_seed"], run["case_label"]]
            launch = dict(opts, metrics_path=directory / "metrics.csv",
                          frontier_trace_path=directory / "decisions.jsonl",
                          network_action_trace_path=directory / "actions.jsonl",
                          local_tracking_trace_dir=directory / "local_tracking")
            return [f"{key}:={value}" for key, value in launch.items()]

        def verify(run, directory):
            _, _, geometry = cases[run["environment_seed"], run["case_label"]]
            return audit_repair(run, directory, geometry)

        results = []
        for run, opts, _ in cases.values():
            actor, rgb = Path(opts["mappo_checkpoint"]), Path(opts["learned_vision_checkpoint"])
            if not args.audit_only:
                recover_probe_attempt(run, PLAN, package, rgb, output, actor, configure, verify)
            result, _ = trial(run, PLAN, package, rgb, output, actor,
                              configure=configure, audit=verify, audit_only=args.audit_only)
            results.append(result)
        write_csv(output / "evaluation_runs.csv", results)
        print(f"Audited {len(results)} runs, {sum(r['verified_visual_crossings'] for r in results)} visual crossings",
              flush=True)


if __name__ == "__main__":
    main()
