"""Trace what each robot selected after a recorded cooldown opportunity."""

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path

from run_policy_goal_retention import read_json_lines


FIELDS = ("run", "mode", "robot", "failure_s", "cooldown_end_s", "next_goal_delay_s",
          "next_goal_distance_m", "next_goal_inside_window", "actor_ticks_in_window",
          "actor_ticks_with_no_goal_or_candidate")


def episode_rows(marker):
    completion = json.loads(marker.read_text())
    raw = marker.parent / completion["directory"]
    mode = completion["result"]["wait_retry_mode"]
    assignments = defaultdict(list)
    opportunities = []
    for event in read_json_lines(raw / "decisions.jsonl"):
        if event["event"] == "assigned":
            assignments[event["robot"]].append(event)
        elif event["event"] == "wait_retry_failure" and event["cooldown_until"] is not None:
            opportunities.append(event)
    actor = defaultdict(list)
    for event in read_json_lines(raw / "actions.jsonl"):
        actor[event["robot"]].append(event)
    for event in opportunities:
        robot, start, end = event["robot"], event["control_stamp"], event["cooldown_until"]
        later = next((row for row in assignments[robot] if row["control_stamp"] >= start), None)
        window = [action for action in actor[robot] if start <= action["stamp_s"] < end]
        yield dict(run=raw.name, mode=mode, robot=robot, failure_s=start, cooldown_end_s=end,
                   next_goal_delay_s=None if later is None else round(later["control_stamp"] - start, 6),
                   next_goal_distance_m=None if later is None else round(
                       math.dist(later["selected_xy"], event["goal_xy"]), 6),
                   next_goal_inside_window=None if later is None else int(later["control_stamp"] < end),
                   actor_ticks_in_window=len(window),
                   actor_ticks_with_no_goal_or_candidate=sum(
                       not action["active_goal"] and action["selectable_frontiers"] == 0 for action in window))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    markers = sorted(args.runs.glob("*.complete.json"))
    if not markers:
        raise ValueError("No completed runs")
    with args.output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        for marker in markers:
            writer.writerows(episode_rows(marker))


if __name__ == "__main__":
    main()
