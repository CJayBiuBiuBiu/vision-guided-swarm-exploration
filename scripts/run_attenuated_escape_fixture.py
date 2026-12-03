"""Test guarded recovery and normal pursuit from recorded low-clearance poses."""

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

from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import create_world
from run_frontier_release_study import schedule
from run_matched_vision_training import csv_rows, write_csv
from run_policy_goal_retention import read_json_lines
from run_rgb_passage_study import check_idle, logs_environment, stop_launch


SOURCE_TREE = "40e21a3c9798056e6762ddb665789638db371c21"
CLEAR_ENTRY_TREE = "e095807ce4158110f8e1e2af8df291eff757f975"
TRANSLATION_WINDOW_TREE = "af6bdbb92463f26f878b6f579ae8b0b2c98de990"
SEED = 84011
SCENE = "offset_switchback"
HORIZON_S = 7.0


def fixture_cases(run, turn_entry=None, translation_window=False):
    robot = "robot1" if turn_entry is not None else "robot2"
    samples = read_json_lines(run / f"local_tracking/{robot}.jsonl")
    waypoints = [event for event in read_json_lines(run / "decisions.jsonl")
                 if event["event"] == "waypoint_visibility" and event["robot"] == robot
                 and event["published_xy"] is not None]
    times = (turn_entry,) if turn_entry is not None else (103.0, 106.16)
    for i, time in enumerate(times, 1):
        row = min(samples, key=lambda sample: abs(sample["sim_s"] - time))
        waypoint = max((event for event in waypoints if event["control_stamp"] <= row["sim_s"]),
                       key=lambda event: event["control_stamp"])
        x, y = row["xy"]
        u, v = waypoint["published_xy"]
        if abs(math.dist((x, y), (u, v)) - row["distance_m"]) > 0.03:
            raise ValueError("Recorded waypoint and local command do not match")
        heading = math.atan2(v - y, u - x) - row["bearing_rad"]
        yaw = (heading + math.pi) % (2 * math.pi) - math.pi
        if turn_entry is not None:
            modes = ("recover", "clear_window" if translation_window else "clear")
        else:
            modes = ("pursue", "recover") if i == 1 else ("recover", "pursue")
        for mode in modes:
            yield dict(case=f"pose_{i}_{mode}", mode=mode, spawn=[x, y, yaw], target=[u, v],
                       sample_s=row["sim_s"], robot=robot)


def drive(agent, actor, case, teleport):
    import rospy
    from gazebo_msgs.msg import ModelState
    from geometry_msgs.msg import Twist
    from motion_safety import clearance_guided_turn_direction
    from route_recovery import displacement_recovery_stop, guarded_recovery_command

    def delta(yaw, reference):
        return (yaw - reference + math.pi) % (2 * math.pi) - math.pi

    x, y, yaw = case["spawn"]
    state = ModelState(model_name=agent.robot_name, reference_frame="world")
    state.pose.position.x, state.pose.position.y, state.pose.position.z = x, y, 0.01
    state.pose.orientation.z, state.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    agent.pub.publish(Twist())
    rospy.sleep(0.3)
    if not teleport(state).success:
        raise ValueError("Gazebo rejected the recorded pose")
    reset = rospy.get_time()
    rospy.sleep(0.65)
    scan = agent.laser_ig.get_msg(timeout=2)
    p0 = agent.get_pose()
    if (scan is None or scan.header.stamp.to_sec() <= reset or math.dist(p0[:2], (x, y)) > 0.04
            or abs(delta(p0[2], yaw)) > 0.04):
        raise ValueError("The paired fixture pose or scan was not ready")

    agent.prev_linear = agent.prev_angular = 0.0
    agent.near_collision_active = False
    agent.target_x, agent.target_y = case["target"]
    direction = clearance_guided_turn_direction(scan.ranges, scan.angle_min, scan.angle_increment,
                                                fallback_direction=1.0)
    start = rospy.get_time()
    now = start
    outcome = None
    translation_start = None
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        x, y, yaw = agent.get_pose()
        elapsed = now - start
        displacement = math.dist((x, y), p0[:2])
        terminal = elapsed >= HORIZON_S
        if case["mode"] == "pursue" and not terminal:
            agent.step(actor)
            forward, turn, phase = agent.prev_linear, agent.prev_angular, "pursue"
        else:
            agent.build_state(motion_context="fixture")
            if case["mode"] != "pursue":
                timing = {}
                if case["mode"] == "clear_window":
                    timing["translation_s"] = now - translation_start if translation_start is not None else 0.0
                outcome = outcome or displacement_recovery_stop(elapsed, displacement, **timing)
            cmd = Twist()
            phase = "end" if terminal else "hold"
            if outcome is None and not terminal:
                scan = agent.laser_ig.get_msg(timeout=0.1)
                phase = "stale"
                if scan is not None:
                    cmd.linear.x, cmd.angular.z, _, _, phase = guarded_recovery_command(
                        scan.ranges, scan.angle_min, scan.angle_increment, scan.range_max,
                        rospy.get_time() - scan.header.stamp.to_sec(), elapsed,
                        direction * delta(yaw, p0[2]), direction,
                        agent.safety_stop_range, agent.safety_slow_range,
                        **({"require_clear_front": True} if case["mode"] in ("clear", "clear_window") else {}))
                    if cmd.linear.x > 0 and translation_start is None:
                        translation_start = now
            agent.pub.publish(cmd)
            forward, turn = cmd.linear.x, cmd.angular.z
        yield dict(elapsed_s=elapsed, x_m=x, y_m=y, yaw_rad=yaw, displacement_m=displacement,
                   phase=phase, linear_mps=forward, angular_rps=turn, min_laser_m=agent.last_min_range,
                   near_collision=int(agent.near_collision_active), outcome=outcome, terminal=int(terminal))
        if terminal:
            break
        rate.sleep()
        now = rospy.get_time()


def check_trajectory(case, path):
    rows = csv_rows(path)
    times = [float(row["elapsed_s"]) for row in rows]
    xy = [tuple(float(row[key]) for key in ("x_m", "y_m")) for row in rows]
    distance = [math.dist(p, xy[0]) for p in xy]
    if (not rows or times[0] != 0 or times != sorted(times) or not HORIZON_S <= times[-1] < HORIZON_S + 0.5
            or rows[-1]["terminal"] != "1" or math.dist(case["spawn"][:2], xy[0]) > 0.04
            or any(abs(float(row["displacement_m"]) - d) > 0.008 for row, d in zip(rows, distance))
            or any(not 0 <= float(row["linear_mps"]) <= 0.260001
                   or abs(float(row["angular_rps"])) > 1.000001 for row in rows)):
        raise ValueError(f"Incomplete or inconsistent fixture trajectory {path}")
    near = [int(row["near_collision"]) for row in rows]
    cleared_at = next((time for time, moved in zip(times, distance) if moved >= 0.65), None)
    return dict(case=case["case"], mode=case["mode"], final_displacement_m=distance[-1],
                cleared_at_s=cleared_at, outcome=rows[-1]["outcome"],
                min_laser_m=min(float(row["min_laser_m"]) for row in rows),
                laser_threshold_entries=sum(n and not p for p, n in zip([0, *near], near)))


def collect(cases, output):
    import rospy
    from gazebo_msgs.srv import SetModelState
    from geometry_msgs.msg import Twist
    from multi_robot_explorer import K, RobotAgent, WEIGHTS_PATH, build_actor_model, tf

    rospy.init_node("attenuated_escape_fixture", anonymous=True)
    session = tf.Session()
    K.set_session(session)
    actor = build_actor_model()
    actor.load_weights(WEIGHTS_PATH)
    agent = RobotAgent(cases[0]["robot"], experiment_seed=SEED, safety_shield_enabled=True,
                       local_tracking_mode="near_goal")
    rospy.wait_for_service("/gazebo/set_model_state", timeout=25)
    teleport = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
    if agent.laser_ig.get_msg(timeout=15) is None or agent.model_states_ig.get_msg(timeout=15) is None:
        raise ValueError("Missing robot or laser before fixture launch")
    try:
        for case in cases:
            accepted = output / f"{case['case']}.csv"
            if accepted.exists():
                check_trajectory(case, accepted)
                continue
            attempt = Path(tempfile.mkdtemp(prefix=f"{case['case']}.", dir=output)) / "trajectory.csv"
            with attempt.open("x", newline="") as stream:
                samples = drive(agent, actor, case, teleport)
                first = next(samples)
                writer = csv.DictWriter(stream, fieldnames=list(first), lineterminator="\n")
                writer.writeheader()
                writer.writerow(first)
                writer.writerows(samples)
            result = check_trajectory(case, attempt)
            os.link(attempt, accepted)
            print(f"COMPLETE {case['case']} displacement={result['final_displacement_m']:.3f} m", flush=True)
    finally:
        agent.pub.publish(Twist())
        session.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ros_project", type=Path)
    parser.add_argument("archived_run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--turn-entry", type=float, help="simulation timestamp of the recorded robot1 stall")
    parser.add_argument("--translation-window", action="store_true",
                        help="start the recovery progress window at the first forward command")
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument("--collect", action="store_true")
    flags.add_argument("--audit-only", action="store_true")
    args = parser.parse_args()
    if args.translation_window and args.turn_entry is None:
        parser.error("--translation-window requires --turn-entry")
    project, archive, output = (path.resolve() for path in (args.ros_project, args.archived_run, args.output))
    package = project / "turtlebot_ddpg"
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    cases = list(fixture_cases(archive, args.turn_entry, args.translation_window))
    if args.collect:
        collect(cases, output)
        return
    tree = subprocess.check_output(["git", "-C", str(project), "write-tree"], text=True).strip()
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    subprocess.run(["git", "-C", str(project), "diff", "--quiet", "--", "turtlebot_ddpg"], check=True)
    expected = SOURCE_TREE if args.turn_entry is None else (
        TRANSLATION_WINDOW_TREE if args.translation_window else CLEAR_ENTRY_TREE)
    if tree != expected or Path(found).resolve() != package:
        raise ValueError("Use the prepared and sourced workspace for this study")
    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        world, reference = create_world(SCENE, schedule("formal")[1][SCENE], output)
        preserve_json(output / "experiment_manifest.json", dict(
            source_tree=tree, runner_sha256=digest(Path(__file__)), world_sha256=digest(world),
            reference_sha256=digest(reference), gazebo_seed=SEED, horizon_s=HORIZON_S,
            trace_sha256=digest(archive / "decisions.jsonl"),
            tracking_sha256=digest(archive / f"local_tracking/{cases[0]['robot']}.jsonl"),
            ddpg_sha256=digest(package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"),
            cases=cases))
        paths = [output / f"{case['case']}.csv" for case in cases]
        if any(not path.is_file() for path in paths):
            if args.audit_only:
                raise ValueError("Missing fixture trajectories")
            check_idle()
            attempt = Path(tempfile.mkdtemp(prefix="launch.", dir=output))
            launch = ["roslaunch", "turtlebot_ddpg", "voronoi_multi_robot.launch", "model:=waffle_pi",
                      "gui:=false", f"world_name:={world}", f"gazebo_seed:={SEED}",
                      "robot1_x:=-4.0", "robot1_y:=-3.8", "robot2_x:=-4.0", "robot2_y:=3.5",
                      "robot3_x:=4.0", "robot3_y:=-3.8"]
            preserve_json(attempt / "inputs.json", launch)
            env = logs_environment(attempt)
            with (attempt / "launch.log").open("xb") as log:
                process = subprocess.Popen(launch, env=env, start_new_session=True, stdin=subprocess.DEVNULL,
                                           stdout=log, stderr=subprocess.STDOUT)
                try:
                    with (attempt / "collector.log").open("xb") as collector:
                        command = [sys.executable, str(Path(__file__)), str(project), str(archive),
                                   str(output), "--collect"]
                        if args.turn_entry is not None:
                            command += ["--turn-entry", str(args.turn_entry)]
                        if args.translation_window:
                            command += ["--translation-window"]
                        subprocess.run(command, env=env, stdout=collector,
                                       stderr=subprocess.STDOUT, timeout=180, check=True)
                    if process.poll() is not None:
                        raise ValueError("Gazebo exited during the fixture")
                finally:
                    stop_launch(process)
        write_csv(output / "summary.csv", [check_trajectory(case, path) for case, path in zip(cases, paths)])
        print(f"VERIFIED {len(cases)} fixed-pose escape trials", flush=True)


if __name__ == "__main__":
    main()
