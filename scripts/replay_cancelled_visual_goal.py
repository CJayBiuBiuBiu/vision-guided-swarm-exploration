"""Replay the cancelled 71323 visual assignment with live Gazebo LiDAR."""

import argparse
import csv
import fcntl
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace

from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import crossing_audit
from run_matched_vision_training import csv_rows, write_csv
from run_policy_goal_retention import read_json_lines
from run_rgb_passage_study import check_idle, logs_environment, stop_launch
from run_visual_door_retest import SOURCE_TREE
from run_visual_causal_study import DDPG_SHA


SEED = 71323
ROBOT = "robot3"
HORIZON = 18.0
CANCELLED_TRACE = "e1c3ef58696ca493a4048f615a64241e49bbbd87cefa0a77fa7e0c0d4fdfb1d6"
MODES = ("original", "short_approach")


def archived_case(source):
    manifest_path = source / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    run = next(row for row in manifest["runs"]
               if row["environment_seed"] == SEED and row["case_label"] == "registered")
    record = json.loads((source / f"eval_{run['seed']}_registered_{SEED}.complete.json").read_text())
    archive = source / record["directory"]
    trace = archive / "decisions.jsonl"
    world = source / "smoke_door.world"
    scene = manifest["worlds"][run["scene"]]
    if digest(trace) != CANCELLED_TRACE or digest(world) != scene["hashes"][world.name]:
        raise ValueError("The cancelled assignment archive or its world changed")
    events = read_json_lines(trace)
    assignment, = [row for row in events if row.get("attempt_id") == 14 and row["event"] == "assigned"]
    outcome, = [row for row in events if row.get("attempt_id") == 14 and row["event"] == "outcome"]
    begin = assignment["elapsed_sim_s"]
    redirect, = [row for row in events if row["event"] == "gain_inspection_result"
                 and row["robot"] == ROBOT and row["elapsed_sim_s"] == begin]
    goal = assignment["selected_xy"]
    if (redirect["reason"] != "redirected" or redirect["selected"] != assignment["selected_frontier_id"]
            or redirect["anchor_xy"] != goal or outcome["outcome"] != "wait"):
        raise ValueError("The logged visual assignment no longer matches this fixture")
    checks = [row["goal_age_s"] for row in events if row["event"] == "policy_recheck_continue"
              and row["robot"] == ROBOT and begin <= row["elapsed_sim_s"] <= outcome["elapsed_sim_s"]]
    origin = redirect["origin_xy"]
    yaw = math.atan2(goal[1] - origin[1], goal[0] - origin[0])
    return dict(world=str(world), world_sha256=digest(world), source_manifest_sha256=digest(manifest_path),
                trace_sha256=digest(trace), geometry=scene["geometry"], start=[*origin, yaw],
                yaw_source="bearing to the inspected anchor, because exact yaw at assignment was not logged",
                goal=goal, map=redirect["map"], recheck_ages_s=checks, goal_id=redirect["selected"])


def set_start(agent, service, pose):
    import rospy
    from gazebo_msgs.msg import ModelState
    from geometry_msgs.msg import Twist

    x, y, yaw = pose
    agent.pub.publish(Twist())
    rospy.sleep(0.45)
    request = ModelState(model_name=ROBOT, reference_frame="world")
    request.pose.position.x, request.pose.position.y, request.pose.position.z = x, y, 0.01
    request.pose.orientation.z, request.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    if not service(request).success:
        raise ValueError("Gazebo rejected the archived start position")
    reset = rospy.get_time()
    rospy.sleep(0.65)
    scan = agent.laser_ig.get_msg(timeout=2)
    actual = agent.get_pose()
    if (scan is None or scan.header.stamp.to_sec() <= reset or math.dist(actual[:2], pose[:2]) > 0.04
            or abs(math.remainder(actual[2] - yaw, 2 * math.pi)) > 0.04):
        raise ValueError("The robot or its fresh LiDAR scan was not ready")
    agent.prev_linear = agent.prev_angular = 0.0
    agent.near_collision_active = False


def drive(agent, actor, case, mode, rechecks):
    import numpy as np
    import rospy
    from geometry_msgs.msg import Point, Twist
    from active_passage import PASSAGE_APPROACH_ARRIVAL_M, PASSAGE_TRACK_Z
    from exploration_coordinator import ARRIVE_THRESH, Coordinator, configure_world
    from passage_information import restore_map

    short = mode == "short_approach"
    goal = tuple(case["goal"])
    configure_world("passage_audit")
    planner = Coordinator.__new__(Coordinator)
    planner.grid, planner.xs, planner.ys = restore_map(case["map"])
    planner.mapping_mode = "laser_scan"
    planner.current_goal = {ROBOT: goal}
    planner.current_goal_id = {ROBOT: case["goal_id"]}
    planner.current_path = {ROBOT: None}
    planner.goal_set_time = {ROBOT: rospy.get_time()}
    planner._control_now = rospy.get_time
    planner._frontier_trace_snapshot = lambda: (rospy.get_time() - planner.goal_set_time[ROBOT], 0.0)
    planner.frontier_trace = SimpleNamespace(
        record=lambda event, **row: rechecks.write(json.dumps(dict(event=event, **row), allow_nan=False) + "\n"))
    planner.clearance_telemetry = SimpleNamespace(
        recent_clearance=lambda name, now: agent.last_min_range if 0 <= now - agent.last_scan_stamp <= 0.4 else None)
    planner.near_collision_clear_range = 0.25
    planner.policy_wait_mode = "cancel"

    tolerance = PASSAGE_APPROACH_ARRIVAL_M if short else ARRIVE_THRESH
    ages = iter(case["recheck_ages_s"])
    next_check = next(ages, None)
    next_plan = 0.0
    waypoint = None
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        elapsed = rospy.get_time() - planner.goal_set_time[ROBOT]
        x, y, yaw = agent.get_pose()
        pos = np.array([x, y])
        agent.build_state()
        outcome = ""
        if math.dist(pos, goal) < tolerance:
            outcome = "anchor_reached"
        elif elapsed >= HORIZON:
            outcome = "timeout"
        elif next_check is not None and elapsed >= next_check:
            if not planner._retain_on_policy_wait(ROBOT, pos, goal, recheck=True):
                outcome = "cancelled"
            next_check = next(ages, None)

        if not outcome and elapsed >= next_plan:
            if short:
                waypoint, _ = planner._passage_short_waypoint(ROBOT, pos, goal)
            else:
                cells = planner._plan_robot_path(ROBOT, planner._cell_index(*pos), planner._cell_index(*goal))
                path = [(planner.xs[ix], planner.ys[iy]) for ix, iy in cells] if cells else None
                waypoint = planner._next_waypoint(pos, goal, path) if path else None
            next_plan = elapsed + 0.25
            if waypoint is None:
                outcome = "blocked"

        if outcome:
            agent.pub.publish(Twist())
            linear, angular, tracker = 0.0, 0.0, "stopped"
        else:
            agent._target_cb(Point(x=waypoint[0], y=waypoint[1], z=PASSAGE_TRACK_Z if short else 0.0))
            agent.step(actor)
            linear, angular, tracker = agent.prev_linear, agent.prev_angular, agent.last_tracking_source

        yield dict(elapsed_s=elapsed, x_m=x, y_m=y, yaw_rad=yaw,
                   anchor_distance_m=math.dist(pos, goal), min_laser_m=agent.last_min_range,
                   tracker=tracker, linear_mps=linear, angular_rps=angular, outcome=outcome)
        if outcome:
            return
        rate.sleep()


def audit(case, output, mode):
    rows = csv_rows(output / "trajectory.csv")
    elapsed = [float(row["elapsed_s"]) for row in rows]
    outcomes = [row["outcome"] for row in rows]
    xy = [tuple(float(row[axis]) for axis in ("x_m", "y_m")) for row in rows]
    if (not elapsed or elapsed != sorted(elapsed) or not 0 <= elapsed[0] < 0.25
            or not elapsed[-1] <= HORIZON + 0.3 or math.dist(xy[0], case["start"][:2]) > 0.04
            or any(outcomes[:-1]) or outcomes[-1] not in {"anchor_reached", "cancelled", "timeout", "blocked"}
            or any(not 0 <= float(row["linear_mps"]) <= 0.260001 for row in rows)):
        raise ValueError(f"Invalid trajectory in {output}")
    events = [row for row in read_json_lines(output / "decisions.jsonl")
              if row["event"] == "policy_recheck_continue"]
    if outcomes[-1] == "cancelled" and (not events or events[-1]["keep"]):
        raise ValueError(f"Missing cancellation record in {output}")
    positions = [dict(elapsed_sim_s=t, coverage_pct=0, robot_positions_json=json.dumps({ROBOT: pos}))
                 for t, pos in zip(elapsed, xy)]
    crossing = crossing_audit(positions, case["geometry"])
    return dict(mode=mode, outcome=outcomes[-1], elapsed_s=elapsed[-1], end_x_m=xy[-1][0],
                end_y_m=xy[-1][1], anchor_distance_m=float(rows[-1]["anchor_distance_m"]),
                min_laser_m=min(float(row["min_laser_m"]) for row in rows),
                rechecks=len(events), final_recheck_reason=events[-1]["reason"] if events else None,
                last_recheck_clearance_m=events[-1]["clearance_m"] if events else None,
                first_crossing_s=crossing["first_crossing_s"],
                passage_hold_steps=sum(row["tracker"] == "passage_hold" for row in rows))


def collect(output, case):
    import rospy
    from gazebo_msgs.srv import SetModelState
    from geometry_msgs.msg import Twist
    from multi_robot_explorer import K, RobotAgent, WEIGHTS_PATH, build_actor_model, tf

    rospy.init_node("cancelled_visual_goal", anonymous=True)
    session = tf.Session()
    K.set_session(session)
    actor = build_actor_model()
    actor.load_weights(WEIGHTS_PATH)
    agent = RobotAgent(ROBOT, experiment_seed=SEED, safety_shield_enabled=True, near_collision_clear_range=0.25)
    rospy.wait_for_service("/gazebo/set_model_state", timeout=30)
    change_pose = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
    if agent.laser_ig.get_msg(timeout=20) is None or agent.model_states_ig.get_msg(timeout=20) is None:
        raise ValueError("Missing robot or filtered scan")
    try:
        for mode in MODES:
            marker = output / (mode + ".complete.json")
            if marker.exists():
                continue
            run = Path(tempfile.mkdtemp(prefix=mode + ".", dir=output))
            set_start(agent, change_pose, case["start"])
            with (run / "decisions.jsonl").open("x", buffering=1) as checks, \
                    (run / "trajectory.csv").open("x", newline="") as stream:
                steps = drive(agent, actor, case, mode, checks)
                first = next(steps)
                writer = csv.DictWriter(stream, fieldnames=list(first))
                writer.writeheader()
                writer.writerow(first)
                writer.writerows(steps)
            result = audit(case, run, mode)
            preserve_json(marker, dict(run=run.name, result=result))
            print(f"COMPLETE {mode} {result}", flush=True)
    finally:
        agent.pub.publish(Twist())
        session.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("project", "smoke", "output"):
        parser.add_argument(name, type=Path)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--collect", action="store_true")
    modes.add_argument("--audit-only", action="store_true")
    args = parser.parse_args()
    project, smoke, output = map(Path.resolve, (args.project, args.smoke, args.output))
    package = project / "turtlebot_ddpg"
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    case = archived_case(smoke)
    if args.collect:
        collect(output, case)
        return

    tree = subprocess.check_output(["git", "-C", project, "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", project, "diff", "--quiet", "--", "turtlebot_ddpg",
                    "turtlebot3_description", "laser_filters"], check=True)
    located = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    ddpg = package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"
    if tree != SOURCE_TREE or Path(located).resolve() != package or digest(ddpg) != DDPG_SHA:
        raise ValueError("Use the patch 47 workspace and the archived DDPG weights")

    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        preserve_json(output / "experiment_manifest.json", dict(
            source_tree=tree, fixture_sha256=digest(Path(__file__)), seed=SEED, ddpg_sha256=DDPG_SHA,
            horizon_s=HORIZON, modes=list(MODES), case=case))
        if any(not (output / (mode + ".complete.json")).exists() for mode in MODES):
            if args.audit_only:
                raise ValueError("Missing live fixture results")
            check_idle()
            trial = Path(tempfile.mkdtemp(prefix="launch.", dir=output))
            launch = ["roslaunch", "turtlebot_ddpg", "voronoi_multi_robot.launch", "gui:=false",
                      "gazebo_lockstep:=true", f"gazebo_seed:={SEED}", f"world_name:={case['world']}",
                      "robot1_x:=-4.0", "robot1_y:=3.5", "robot2_x:=-4.0", "robot2_y:=-3.8",
                      "robot3_x:=1.3", "robot3_y:=1.62"]
            preserve_json(trial / "inputs.json", launch)
            env = logs_environment(trial)
            with (trial / "launch.log").open("xb") as log, (trial / "collector.log").open("xb") as collector:
                process = subprocess.Popen(launch, env=env, start_new_session=True, stdin=subprocess.DEVNULL,
                                           stdout=log, stderr=subprocess.STDOUT)
                try:
                    subprocess.run([sys.executable, str(Path(__file__)), str(project), str(smoke), str(output),
                                    "--collect"], env=env, stdout=collector, stderr=subprocess.STDOUT,
                                   timeout=180, check=True)
                    if process.poll() is not None:
                        raise ValueError("Gazebo stopped before the fixture ended")
                finally:
                    stop_launch(process)
        results = []
        for mode in MODES:
            record = json.loads((output / (mode + ".complete.json")).read_text())
            result = audit(case, output / record["run"], mode)
            if record["result"] != result:
                raise ValueError("Fixture trajectory differs from its completion record")
            results.append(result)
        write_csv(output / "summary.csv", results)
        print(f"VERIFIED {len(results)} live fixture trajectories", flush=True)


if __name__ == "__main__":
    main()

