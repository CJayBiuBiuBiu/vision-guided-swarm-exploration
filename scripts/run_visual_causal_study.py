"""Run registered, spatially misregistered and LiDAR-only visual evaluations."""

import argparse
import fcntl
import json
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET

from audit_gain_passage import audit_gain
from run_clearance_study import digest, preserve_json
from run_depth_corridor_study import BLOCK_CENTRES, count_block_contacts, trial_world
from run_depth_velocity_study import audit_depth_velocity
from run_dynamic_passage_study import ARENA, create_world, crossing_audit
from run_gain_passage_study import schedule as prior_door_schedule
from run_matched_vision_training import csv_rows, trial, write_csv
from run_policy_goal_retention import audit_decisions, read_json_lines
from run_wait_aligned_training import PLAN, recover_probe_attempt
from run_wait_margin_study import ACTOR_SHA256, RGB_SHA, ROBOTS, audit_rechecks, launch_arguments, node_log, verify_actions


SOURCE_TREE = "003be18f6c7ccd92996afd0cd5d0a2787decd469"
DDPG_SHA = "2eae93434e7cc755f15992a73edec561ae2569e0573c4b9faf6b4d85a443bc21"
CONDITIONS = ("lidar", "registered", "misregistered")
ORDERS = tuple(tuple(CONDITIONS[(start + step * sign) % 3] for step in range(3))
               for sign in (1, -1) for start in range(3))


def passage_geometry(index):
    wall = (-0.55, 0.65, -0.38, 0.37, -0.22, 0.17)[index % 6]
    centres = (-1.78 + 0.09 * (index % 6), 1.65 + 0.07 * (index % 6))
    widths = (1.12, 0.27 if index % 3 == 0 else 1.04)
    if index % 2:
        widths = widths[::-1]
    openings = [(centre - width / 2, centre + width / 2)
                for centre, width in zip(centres, widths)]
    ends = [ARENA[0], *[edge for opening in openings for edge in opening], ARENA[2]]
    obstacles = [(ends[i], wall - 0.1, ends[i + 1], wall + 0.1) for i in (0, 2, 4)]
    blocked = (index + 1) % 2 if index % 3 == 1 else None
    if blocked is not None:
        left, right = openings[blocked]
        obstacles.append((left - 0.15, wall - 0.67, right + 0.15, wall - 0.51))
    if index >= 6:
        openings = [(-right, -left) for left, right in reversed(openings)]
        obstacles = [(-right, bottom, -left, top) for left, bottom, right, top in obstacles]
        blocked = None if blocked is None else 1 - blocked
    return dict(arena=ARENA, wall_y=wall, openings=openings, obstacles=obstacles,
                blocked_exit=blocked, spawn_y=max(4.18, wall + 3.65),
                spawn_yaw=-1.57 + 0.035 * (index % 4 - 1))


def cases(stage):
    if stage == "smoke":
        _, door = prior_door_schedule("formal")
        return [
            ("door", "smoke_door", "passage_audit", 71323, 120, door["gain_west_exit"]),
            ("low", "smoke_blocks", "hu_aligned", 67011, 60, {"centres": BLOCK_CENTRES}),
        ]
    doors = [("door", f"door_{i:02d}", "passage_audit", 89400 + i, 120, passage_geometry(i))
             for i in range(12)]
    blocks = []
    for i in range(12):
        offset = (-0.35, -0.22, -0.11, 0.12, 0.24, 0.37)[i % 6]
        centres = [(x + offset, y + 0.09 * (-1) ** (j + i) * (1 + i % 3))
                   for j, (x, y) in enumerate(BLOCK_CENTRES)]
        layout = "hu_aligned" if i % 2 == 0 else "hu_layout_c"
        blocks.append(("low", f"blocks_{i:02d}", layout, 89500 + i, 120, {"centres": centres}))
    clear = [("low", f"clear_{i:02d}", layout, 89520 + i, 120, {"centres": []})
             for i, layout in enumerate(("hu_aligned", "hu_layout_c"))]
    return [item for pair in zip(doors, blocks) for item in pair] + clear


def write_block_world(base, directory, name, centres):
    path = directory / (name + ".world")
    if not centres:
        data = base.read_bytes()
    else:
        root = ET.fromstring(trial_world(base, "low_blocks"))
        for index, (x, y) in enumerate(centres, 1):
            pose = root.find(f"./world/model[@name='low_block_{index}']/pose")
            _, _, z, roll, pitch, yaw = pose.text.split()
            pose.text = f"{x} {y} {z} {roll} {pitch} {yaw}"
        data = ET.tostring(root, encoding="utf-8", xml_declaration=True)
    try:
        with path.open("xb") as stream:
            stream.write(data)
    except FileExistsError:
        if path.read_bytes() != data:
            raise ValueError(f"World changed in {path}")
    return path


def audit(run, directory, geometry):
    rows = csv_rows(directory / "metrics.csv")
    events = read_json_lines(directory / "decisions.jsonl")
    mode, header = run["case_label"], events[0]
    door = run["family"] == "door"
    misregistered = mode == "misregistered"
    depth = "off" if door else "observe" if mode == "lidar" else "limit"
    logs = {name: node_log(directory, name + "_explorer") for name in ROBOTS}
    if (header["rgb_passage_mirror"] != (door and misregistered)
            or header["depth_velocity_unregistered"] != (not door and misregistered)
            or header["depth_velocity_mode"] != depth
            or header.get("rgb_passage_mode", "off") != ("rerank" if door and mode != "lidar" else "off")
            or header["reference_mask_override"] != door
            or {row["control_progress_mode"] for row in rows} != {"observed_free_area"}
            or any(int(row["tail_completion_activations"]) for row in rows)
            or any(f"[{name}] safety shield: enabled=True" not in log for name, log in logs.items())):
        raise ValueError(f"Unexpected perception or control mode in {directory}")
    actions = verify_actions(run, directory)
    common = dict(**actions, **audit_decisions(run, directory, logs),
                  **audit_rechecks(run, directory, actions["recheck_requests"]))
    if door:
        if mode != "lidar":
            common.update(audit_gain(run, events, directory))
        elif any(event["event"].startswith(("gain_", "passage_")) for event in events):
            raise ValueError(f"Camera intervention leaked into the LiDAR arm in {directory}")
        common.update(crossing_audit(rows, geometry))
    else:
        for robot in ROBOTS:
            timeline = read_json_lines(directory / f"{robot}_depth_velocity.jsonl")
            if not timeline or any(event["unregistered"] != misregistered for event in timeline):
                raise ValueError(f"Wrong depth registration in {directory}")
        common.update(audit_depth_velocity(directory, depth), block_contacts=count_block_contacts(events))
    return common


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("smoke", "confirmation"))
    for name in ("project", "actor", "rgb", "output"):
        parser.add_argument(name, type=Path)
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--plan-only", action="store_true")
    options.add_argument("--audit-only", action="store_true")
    args = parser.parse_args()
    project, actor, rgb, output = map(Path.resolve, (args.project, args.actor, args.rgb, args.output))
    package = project / "turtlebot_ddpg"
    ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
    tree = subprocess.check_output(["git", "-C", project, "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", project, "diff", "--quiet", "--", "turtlebot_ddpg",
                    "turtlebot3_description", "laser_filters"], check=True)
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    if (Path(found).resolve() != package or tree != SOURCE_TREE
            or (digest(actor), digest(rgb), digest(ddpg)) != (ACTOR_SHA256, RGB_SHA, DDPG_SHA)):
        raise ValueError("The sourced ROS tree or frozen checkpoints differ")
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with (output / ".experiment.lock").open("a") as output_lock:
            fcntl.flock(output_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            library = {}
            runs = []
            counters = {"door": 0, "low": 0}
            for family, name, layout, seed, horizon, geometry in cases(args.stage):
                files = (create_world(name, geometry, output) if family == "door" else
                         (write_block_world(package / "worlds" / f"{layout}_arena.world",
                                            output, name, geometry["centres"]),))
                library[name] = files, geometry
                order = ORDERS[counters[family] % len(ORDERS)]
                counters[family] += 1
                runs.extend(dict(stage="eval", family=family, scene=name, layout=layout, seed=62600,
                                 environment_seed=seed, horizon=horizon, cue="lidar", rule_cue="lidar",
                                 strategy="margin", wait_mode="cancel", case_label=condition, order=i)
                            for i, condition in enumerate(order, 1))
            scripts = ("audit_gain_passage", "run_active_passage_study", "run_clearance_study",
                       "run_depth_corridor_study", "run_depth_velocity_study", "run_dynamic_passage_study",
                       "run_gain_passage_study", "run_matched_vision_training", "run_policy_goal_retention",
                       "run_rgb_clearance_guard_study", "run_rgb_passage_study", "run_wait_aligned_training",
                       "run_wait_margin_study", Path(__file__).stem)
            preserve_json(output / "experiment_manifest.json", dict(
                stage=args.stage, tree=tree, models=dict(actor=digest(actor), rgb=digest(rgb), ddpg=digest(ddpg)),
                worlds={name: dict(geometry=json.loads(json.dumps(geometry)),
                                   hashes={path.name: digest(path) for path in files})
                        for name, (files, geometry) in library.items()},
                scripts={n: digest(Path(__file__).with_name(n + ".py")) for n in scripts}, runs=runs))
            if args.plan_only:
                return

            def configure(run, plan, package, rgb, directory, actor):
                files, geometry = library[run["scene"]]
                mode = run["case_label"]
                overrides = dict(world_name=files[0], tail_completion_enabled="false",
                                 gazebo_lockstep="true", depth_corridor_mode="off")
                if run["family"] == "door":
                    overrides.update(reference_obstacles_path=files[1], rgb_passage_geometry="projected_width",
                                     rgb_passage_mode="off" if mode == "lidar" else "rerank",
                                     rgb_passage_strategy="passive" if mode == "lidar" else "gain_region",
                                     rgb_passage_mirror=str(mode == "misregistered").lower())
                    for i, x in enumerate((-1.65, 0.0, 1.65), 1):
                        overrides.update({f"robot{i}_x": x, f"robot{i}_y": geometry["spawn_y"],
                                          f"robot{i}_yaw": geometry["spawn_yaw"]})
                else:
                    overrides.update(depth_velocity_mode="observe" if mode == "lidar" else "limit",
                                     depth_velocity_trace_dir=directory,
                                     depth_velocity_unregistered=str(mode == "misregistered").lower())
                arguments = launch_arguments(run, package, actor, rgb, directory)
                return [arg for arg in arguments if arg.split(":=", 1)[0] not in overrides] + [
                    f"{name}:={value}" for name, value in overrides.items()]

            def audit_run(run, directory):
                return audit(run, directory, library[run["scene"]][1])

            results = {"door": [], "low": []}
            for run in runs:
                if not args.audit_only:
                    recover_probe_attempt(run, PLAN, package, rgb, output, actor, configure, audit_run)
                result, _ = trial(run, PLAN, package, rgb, output, actor, configure=configure,
                                  audit=audit_run, audit_only=args.audit_only)
                results[run["family"]].append(result)
            for name in library:
                hashes = {row["coverage_mask_sha256"] for rows in results.values()
                          for row in rows if row["scene"] == name}
                if len(hashes) != 1:
                    raise ValueError(f"Paired coverage masks differ for {name}")
            for family, rows in results.items():
                fields = sorted({key for row in rows for key in row})
                write_csv(output / f"{family}_runs.csv", [{key: row.get(key) for key in fields} for row in rows])


if __name__ == "__main__":
    main()
