"""Replay a recorded door approach with the production local controller."""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from run_clearance_study import digest, preserve_json
from run_dynamic_passage_study import create_world, crossing_audit
from run_frontier_release_study import schedule
from run_matched_vision_training import csv_rows, write_csv
from run_rgb_passage_study import check_idle, logs_environment, stop_launch


SOURCE_TREE = "02779f0eb9c119b10e6ff9b8cd33fbfb0d5065a5"
ARCHIVE_SHA256 = "6ea999ee5a690ed9bceabf77a1d7f827a1c3ab620cd434a52cffd50335c058c6"
SEED = 84011
SCENE = "offset_switchback"
HORIZON = 17.0


def fixtures(trace):
    events = [json.loads(line) for line in trace.read_text().splitlines()]
    probes = [row for row in events if row["event"] == "opening_probe_start" and row["robot"] == "robot1"]
    probe, = probes
    waypoints = [row for row in events if row["event"] == "waypoint_visibility"
                 and row["robot"] == probe["robot"] and row["frontier_id"] == probe["frontier_id"]]
    cases = []
    for index, offset in enumerate((1.5, 3.75)):
        frame = next(i for i, row in enumerate(waypoints)
                     if row["elapsed_sim_s"] >= probe["elapsed_sim_s"] + offset)
        sample, previous = waypoints[frame], waypoints[frame - 2]
        x, y = sample["origin_xy"]
        px, py = previous["origin_xy"]
        modes = (2.5, 0.85) if index == 0 else (0.85, 2.5)
        for lookahead in modes:
            cases.append(dict(name=f"start{index + 1}_{'short' if lookahead < 1 else 'long'}",
                              lookahead=lookahead, spawn=[x, y, math.atan2(y - py, x - px)],
                              map=sample["map"], gate=probe["gate"], normal=probe["normal"],
                              stem=probe["stem"], archived_sample_s=sample["elapsed_sim_s"]))
    return cases


def drive(agent, actor, case, change_pose):
    import numpy as np
    import rospy
    from gazebo_msgs.msg import ModelState
    from geometry_msgs.msg import Twist
    from exploration_coordinator import GRID_RES, astar_grid, waypoint_along_path
    from opening_probe import Opening, RETRY_MAX_ROUTE_M, probe_route
    from passage_information import restore_map
    from waypoint_visibility import visible_lookahead

    x, y, yaw = case["spawn"]
    state = ModelState(model_name=agent.robot_name, reference_frame="world")
    state.pose.position.x, state.pose.position.y, state.pose.position.z = x, y, 0.01
    state.pose.orientation.z, state.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    agent.pub.publish(Twist())
    rospy.sleep(0.30)
    if not change_pose(state).success:
        raise ValueError("Gazebo rejected the fixture pose")
    reset_at = rospy.get_time()
    rospy.sleep(0.65)
    agent.prev_linear = agent.prev_angular = 0.0
    agent.near_collision_active = False
    scan = agent.laser_ig.get_msg(timeout=2)
    observed = agent.get_pose()
    if scan is None or scan.header.stamp.to_sec() <= reset_at or math.dist(observed[:2], (x, y)) > 0.04:
        raise ValueError("The robot or laser was not ready at the fixture pose")

    grid, xs, ys = restore_map(case["map"])
    opening = Opening(tuple(case["gate"]), tuple(case["normal"]),
                      tuple(tuple(cell) for cell in case["stem"]))
    final = (xs[opening.stem[-1][0]], ys[opening.stem[-1][1]])

    def cell(x, y):
        return (int(np.clip((x - (xs[0] - GRID_RES / 2)) / GRID_RES, 0, len(xs) - 1)),
                int(np.clip((y - (ys[0] - GRID_RES / 2)) / GRID_RES, 0, len(ys) - 1)))

    now = begin = rospy.get_time()
    next_update = begin
    waypoint = None
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        x, y, yaw = agent.get_pose()
        pos = np.asarray([x, y])
        if now >= next_update:
            start = cell(*pos)
            scan_grid = grid.copy()
            scan_grid[start[1], start[0]] = 1
            route = probe_route(scan_grid, start, opening, astar_grid, GRID_RES, RETRY_MAX_ROUTE_M)
            waypoint = None
            if route:
                path = [(xs[ix], ys[iy]) for ix, iy in route]
                requested = waypoint_along_path(path, pos, case["lookahead"])
                waypoint = visible_lookahead(scan_grid, pos, path, requested, cell, case["lookahead"],
                                             avoid_occupied_corners=True)
            next_update = now + 0.25
        reached = math.dist(pos, final) <= 0.12
        finished = reached or now - begin >= HORIZON
        status = "end" if finished else "hold"
        if finished or waypoint is None:
            agent.pub.publish(Twist())
            agent.prev_linear = agent.prev_angular = 0.0
            agent.build_state()
        else:
            agent.target_x, agent.target_y = waypoint
            agent.step(actor)
            status = agent.last_tracking_source
        yield dict(elapsed_s=now - begin, x_m=x, y_m=y, yaw_rad=yaw, tracker=status,
                   waypoint_distance_m=math.dist(pos, waypoint) if waypoint is not None else None,
                   min_laser_m=agent.last_min_range, linear_mps=agent.prev_linear,
                   angular_rps=agent.prev_angular, near_collision=int(agent.near_collision_active),
                   reached=int(reached), terminal=int(finished))
        if finished:
            break
        rate.sleep()
        now = rospy.get_time()


def audit_case(case, path, geometry):
    rows = csv_rows(path)
    xyz = [tuple(float(row[key]) for key in ("x_m", "y_m", "yaw_rad")) for row in rows]
    times = [float(row["elapsed_s"]) for row in rows]
    velocities = [float(row["linear_mps"]) for row in rows]
    if (not rows or times[0] != 0 or times != sorted(times) or
            math.dist(xyz[0][:2], case["spawn"][:2]) > 0.04 or abs(xyz[0][2] - case["spawn"][2]) > 0.04
            or rows[-1]["terminal"] != "1" or any(row["terminal"] != "0" for row in rows[:-1])
            or not (rows[-1]["reached"] == "1" or HORIZON <= times[-1] < HORIZON + 0.5)
            or any(not 0 <= value <= 0.260001 for value in velocities)):
        raise ValueError(f"Invalid fixture trajectory in {path}")
    positions = [dict(elapsed_sim_s=time, coverage_pct=0,
                      robot_positions_json=json.dumps(dict(robot1=sample[:2])))
                 for time, sample in zip(times, xyz)]
    crossing = crossing_audit(positions, geometry)
    near = [int(row["near_collision"]) for row in rows]
    return dict(name=case["name"], lookahead_m=case["lookahead"],
                start_x=xyz[0][0], start_y=xyz[0][1], start_yaw=xyz[0][2],
                first_crossing_s=crossing["first_crossing_s"], target_reached=int(rows[-1]["reached"]),
                end_y=xyz[-1][1], near_goal_steps=sum(row["tracker"] == "near_goal" for row in rows),
                ddpg_steps=sum(row["tracker"] == "ddpg" for row in rows),
                laser_threshold_entries=sum(n and not p for p, n in zip([0] + near, near)),
                min_laser_m=min(float(row["min_laser_m"]) for row in rows))


def collect(output, cases, geometry):
    import rospy
    from gazebo_msgs.srv import SetModelState
    from geometry_msgs.msg import Twist
    from multi_robot_explorer import K, RobotAgent, WEIGHTS_PATH, build_actor_model, tf

    rospy.init_node("door_tracking_fixture", anonymous=True)
    session = tf.Session()
    K.set_session(session)
    actor = build_actor_model()
    actor.load_weights(WEIGHTS_PATH)
    agent = RobotAgent("robot1", experiment_seed=SEED, safety_shield_enabled=True,
                       local_tracking_mode="near_goal")
    rospy.wait_for_service("/gazebo/set_model_state", timeout=25)
    change_pose = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
    if agent.laser_ig.get_msg(timeout=15) is None or agent.model_states_ig.get_msg(timeout=15) is None:
        raise ValueError("Missing robot or laser before fixture launch")
    try:
        for case in cases:
            result = output / f"{case['name']}.csv"
            if result.exists():
                audit_case(case, result, geometry)
                continue
            attempt = Path(tempfile.mkdtemp(prefix=case["name"] + ".", dir=output))
            import csv
            with (attempt / "local_tracking.jsonl").open("x", buffering=1) as tracking, \
                    (attempt / "trajectory.csv").open("x", newline="") as trajectory:
                agent.local_tracking_trace = tracking
                steps = drive(agent, actor, case, change_pose)
                first = next(steps)
                writer = csv.DictWriter(trajectory, fieldnames=list(first), lineterminator="\n")
                writer.writeheader()
                writer.writerow(first)
                writer.writerows(steps)
            row = audit_case(case, attempt / "trajectory.csv", geometry)
            os.link(attempt / "trajectory.csv", result)
            print(f"COMPLETE {case['name']} crossing={row['first_crossing_s']}", flush=True)
    finally:
        agent.pub.publish(Twist())
        session.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ros_project", type=Path)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument("--collect", action="store_true")
    flags.add_argument("--audit-only", action="store_true")
    args = parser.parse_args()
    project, trace, output = (p.resolve() for p in (args.ros_project, args.archive, args.output))
    package = project / "turtlebot_ddpg"
    sys.path.insert(0, str(package / "scripts/voronoi_exploration"))
    _, geometries = schedule("formal")
    geometry = geometries[SCENE]
    cases = fixtures(trace)
    if args.collect:
        collect(output, cases, geometry)
        return
    found = subprocess.check_output(["rospack", "find", "turtlebot_ddpg"], text=True).strip()
    tree = subprocess.check_output(["git", "-C", str(project), "write-tree"], text=True).strip()
    subprocess.run(["git", "-C", str(project), "diff", "--quiet", "--", "turtlebot_ddpg"], check=True)
    if Path(found).resolve() != package or tree != SOURCE_TREE or digest(trace) != ARCHIVE_SHA256:
        raise ValueError("The source workspace or recorded probe differs from the specified fixture")
    output.mkdir(parents=True, exist_ok=True)
    with (Path.home() / ".vision_gazebo_experiment.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        world, reference = create_world(SCENE, geometry, output)
        preserve_json(output / "experiment_manifest.json", dict(
            source_tree=tree, archive_sha256=digest(trace), runner_sha256=digest(Path(__file__)),
            ddpg_sha256=digest(package / "scripts/fd_replay/play_human_data/actormodel-450-500.h5"),
            world_sha256=digest(world), reference_sha256=digest(reference),
            gazebo_seed=SEED, horizon_s=HORIZON, cases=cases))
        if any(not (output / f"{case['name']}.csv").is_file() for case in cases):
            if args.audit_only:
                raise ValueError("Missing fixture trajectories")
            check_idle()
            attempt = Path(tempfile.mkdtemp(prefix="launch.", dir=output))
            launch = ["roslaunch", "turtlebot_ddpg", "voronoi_multi_robot.launch",
                      "gui:=false", f"world_name:={world}", f"gazebo_seed:={SEED}",
                      "robot1_x:=-4.0", "robot1_y:=3.5", "robot2_x:=-4.0", "robot2_y:=-3.8",
                      "robot3_x:=4.0", "robot3_y:=-3.8"]
            preserve_json(attempt / "inputs.json", launch)
            env = logs_environment(attempt)
            with (attempt / "launch.log").open("xb") as log:
                process = subprocess.Popen(launch, env=env, start_new_session=True,
                                           stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)
                try:
                    with (attempt / "collector.log").open("xb") as log:
                        subprocess.run([sys.executable, str(Path(__file__)), str(project),
                                        str(trace), str(output), "--collect"], env=env,
                                       stdout=log, stderr=subprocess.STDOUT, timeout=240, check=True)
                    if process.poll() is not None:
                        raise ValueError("Gazebo exited during the door fixture")
                finally:
                    stop_launch(process)
        results = [audit_case(case, output / f"{case['name']}.csv", geometry) for case in cases]
        write_csv(output / "summary.csv", results)
        print(f"VERIFIED {len(results)} fixture trials", flush=True)


if __name__ == "__main__":
    main()
