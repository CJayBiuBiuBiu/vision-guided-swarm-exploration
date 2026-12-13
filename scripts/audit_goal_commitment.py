"""Verify that training and evaluation consume the guarded action mask."""

import math
import re

from run_policy_goal_retention import SHIELD_CLEARANCE, read_json_lines
from run_wait_margin_study import node_log


WAIT_ACTION = 49


def audit_goal_commitment(run, trace, directory):
    window = run["goal_commitment_s"]
    if trace[0]["goal_commitment_s"] != window:
        raise ValueError(f"Unexpected goal commitment configuration in {directory}")
    masks = set()
    for row in trace:
        if row["event"] != "goal_commitment_mask":
            continue
        key = (row["robot"], row["observation_stamp_ns"])
        if (key in masks or not 0 <= row["goal_age_s"] < window
                or not math.isfinite(row["clearance_m"])
                or row["clearance_m"] <= SHIELD_CLEARANCE or row["goal_id"] is None):
            raise ValueError(f"Invalid masked observation in {directory}")
        masks.add(key)
    if run["stage"] == "train":
        log = node_log(directory, "mappo_train")
        decisions = [(robot, int(stamp), int(action)) for robot, stamp, action in re.findall(
            r"\[mappo_train\] goal commitment robot=(\w+) observation=(\d+) action=(\d+)", log)]
    else:
        actions = read_json_lines(directory / "actions.jsonl")
        decisions = [(row["robot"], row["observation_stamp_ns"], row["action_index"])
                     for row in actions if row["active_goal"] and not row["can_wait"]]
    # The adapter masks WAIT. The current frontier can remain selectable.
    if any((robot, stamp) not in masks or not 0 <= action < WAIT_ACTION
           for robot, stamp, action in decisions):
        raise ValueError(f"Invalid action for a masked WAIT observation in {directory}")
    return dict(commitment_observations=len(masks), commitment_actions=len(decisions))
