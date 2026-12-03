"""Diagnose why a completed run did or did not meet the shield-stall thresholds."""

import argparse
from bisect import bisect_right
from collections import Counter
import csv
import json
from pathlib import Path
import sys

from run_policy_goal_retention import read_json_lines


def replay(trace, samples, robot, stall_class, min_speed, sample_gate=None):
    # Align coordinator elapsed time with the local controller's simulation clock.
    offsets = Counter(round(event["control_stamp"] - event["elapsed_sim_s"], 3)
                      for event in trace if event["event"] == "waypoint_visibility")
    origin = offsets.most_common(1)[0][0]
    retirements = sorted(event["elapsed_sim_s"] + origin for event in trace
                         if event["event"] == "policy_waypoint_retired" and event["robot"] == robot)
    monitor = stall_class(3.0, 0.15)
    previous = float("-inf")
    max_active_s = max_interrupted_s = 0.0
    first_candidate = None
    for sample in samples:
        now = sample["sim_s"]
        for stamp in retirements[bisect_right(retirements, previous):bisect_right(retirements, now)]:
            monitor.pause(stamp)
        eligible = (sample["front_laser_m"] <= 0.20 and sample["requested_mps"] >= min_speed
                    and 0 <= now - sample["scan_s"] <= 0.40)
        if sample_gate is not None:
            eligible = sample_gate(sample)
        ready = monitor.observe(now, sample["xy"], eligible)
        max_active_s = max(max_active_s, monitor.active_s)
        if monitor.interruptions:
            max_interrupted_s = max(max_interrupted_s, monitor.active_s)
        if ready and first_candidate is None:
            first_candidate = round(now - origin, 3)
        previous = now
    return dict(replay_max_active_s=round(max_active_s, 3),
                replay_max_interrupted_active_s=round(max_interrupted_s, 3),
                replay_first_candidate_elapsed_s=first_candidate)


def diagnose(marker, stall_class, min_speed):
    raw = marker.parent / json.loads(marker.read_text())["directory"]
    trace = read_json_lines(raw / "decisions.jsonl")
    assigned = {event["attempt_id"]: event["elapsed_sim_s"] for event in trace
                if event["event"] == "assigned"}
    rechecks = {(event["robot"], event["elapsed_sim_s"]): event["reason"]
                for event in trace if event["event"] == "policy_recheck_continue" and not event["keep"]}
    for path in sorted((raw / "local_tracking").glob("*.jsonl")):
        robot = path.stem
        samples = read_json_lines(path)
        near = [sample for sample in samples if sample["front_laser_m"] <= 0.20]
        forward = [sample for sample in near if sample["requested_mps"] >= min_speed]
        eligible = [sample for sample in forward if 0 <= sample["sim_s"] - sample["scan_s"] <= 0.40]
        early_waits = [event for event in trace if event["event"] == "outcome" and event["outcome"] == "wait"
                       and event["robot"] == robot and event["elapsed_sim_s"] - assigned[event["attempt_id"]] <= 3]
        reasons = Counter(rechecks.get((robot, event["elapsed_sim_s"])) for event in early_waits)
        yield dict(stage=marker.parent.name, run=marker.name[:-len(".complete.json")], robot=robot,
                   navigation_samples=len(samples), min_front_laser_m=min(row["front_laser_m"] for row in samples),
                   low_clearance_samples=len(near), low_clearance_forward_requests=len(forward),
                   eligible_samples=len(eligible), early_waits=len(early_waits),
                   early_waits_clearance_low=reasons["clearance_low"],
                   early_waits_disconnected=reasons["blocked_or_disconnected"],
                   **replay(trace, samples, robot, stall_class, min_speed))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ros_package", type=Path)
    parser.add_argument("study", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.ros_package / "scripts/voronoi_exploration"))
    from shield_stall import MIN_FORWARD_REQUEST_MPS, ShieldStall

    rows = [row for phase in ("smoke", "formal")
            for marker in sorted((args.study / phase).glob("*.complete.json"))
            for row in diagnose(marker, ShieldStall, MIN_FORWARD_REQUEST_MPS)]
    if not rows:
        raise ValueError("No completed trials to diagnose")
    with args.output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
