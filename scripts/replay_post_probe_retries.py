"""Find archived assignments that coincided with a simulated retry cooldown."""

import argparse
from collections import Counter
from pathlib import Path
import sys

from run_clearance_study import digest, preserve_json
from run_policy_goal_retention import SHIELD_CLEARANCE, read_json_lines


def replay(events):
    from policy_goal import WaitRetryMemory, post_probe_retry_reason

    memory = WaitRetryMemory()
    last_probe = {}
    active_goal = {}
    counts = Counter()
    blocked = []
    for event in events:
        kind = event["event"]
        if kind not in ("opening_probe_end", "assigned", "policy_wait", "outcome"):
            continue
        robot, now = event["robot"], event["elapsed_sim_s"]
        if kind == "opening_probe_end" and event["reason"] == "reached":
            last_probe[robot] = now
            counts["completed_probes"] += 1
        elif kind == "assigned":
            target = event["selected_xy"]
            active_goal[robot] = (event["selected_frontier_id"], target)
            if not memory.available(robot, target, now):
                blocked.append(dict(robot=robot, assignment_s=now, target_xy=target))
        elif kind == "policy_wait" and robot in active_goal and not event["keep"]:
            goal_id, goal = active_goal[robot]
            if goal_id != event["active_frontier_id"]:
                continue
            reason = post_probe_retry_reason(now, last_probe.get(robot), event["clearance_m"],
                                             SHIELD_CLEARANCE)
            recorded, expiry = memory.record(robot, goal, now, reason, event["goal_age_s"])
            counts["eligible_waits"] += recorded
            counts["cooldown_opportunities"] += expiry is not None
        elif kind == "outcome":
            active_goal.pop(robot, None)
    return dict(counts=counts, assignments_in_cooldown=blocked)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ros_project", type=Path)
    parser.add_argument("decision_trace", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.ros_project / "turtlebot_ddpg/scripts/voronoi_exploration"))
    preserve_json(args.output, dict(trace_sha256=digest(args.decision_trace),
                                   **replay(read_json_lines(args.decision_trace))))


if __name__ == "__main__":
    main()
