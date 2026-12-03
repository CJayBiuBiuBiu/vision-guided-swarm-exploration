"""Replay robot-local cooldowns and count rapid retries of nearby targets."""

import math

from run_policy_goal_retention import SHIELD_CLEARANCE


def audit_wait_retry(run, events, directory):
    from policy_goal import (
        EARLY_WAIT_S, POST_PROBE_RETRY_MODES, WAIT_RETRY_ENFORCED_MODES,
        WAIT_RETRY_RADIUS_M, WaitRetryMemory, post_probe_retry_reason,
    )

    def require(condition, message):
        if not condition:
            raise ValueError(f"{message} in {directory}")

    mode = run["wait_retry_mode"]
    post_probe = mode in POST_PROBE_RETRY_MODES
    enforced = mode in WAIT_RETRY_ENFORCED_MODES
    require([row["mode"] for row in events if row["event"] == "wait_retry_mode"] == [mode],
            "Unexpected WAIT retry mode")
    memory = WaitRetryMemory()
    rechecks = {}
    reached_at = {}
    recent_failures = {}
    last_targets = {}
    failures = cooldowns = quick_retries = 0
    for event in events:
        kind = event["event"]
        if kind not in ("policy_recheck_continue", "policy_wait", "opening_probe_end",
                        "wait_retry_failure", "assigned",
                        "passage_continuation_decision"):
            continue
        robot = event["robot"]
        if kind == "opening_probe_end":
            if event["reason"] == "reached":
                reached_at[robot] = event["control_stamp"]
        elif kind == ("policy_wait" if post_probe else "policy_recheck_continue"):
            rechecks[robot] = event
        elif kind == "wait_retry_failure":
            recheck = rechecks[robot]
            now = event["control_stamp"]
            reason = recheck["reason"]
            if post_probe:
                require(reason == "cancel", "Post-probe cooldown must follow a plain WAIT")
                reason = post_probe_retry_reason(now, reached_at.get(robot), recheck["clearance_m"],
                                                 SHIELD_CLEARANCE)
            require(reason == "clearance_low" and not recheck["keep"]
                    and recheck["elapsed_sim_s"] == event["elapsed_sim_s"]
                    and recheck["goal_age_s"] == event["goal_age_s"]
                    and recheck["clearance_m"] == event["clearance_m"]
                    and 0 <= event["goal_age_s"] <= EARLY_WAIT_S
                    and last_targets.get(robot) == event["goal_xy"],
                    "Missing matching early low-clearance WAIT evidence")
            recent_failures[robot] = event
            recorded, until = memory.record(robot, event["goal_xy"], now, reason, event["goal_age_s"])
            require(recorded and until == event["cooldown_until"], "WAIT retry cooldown differs")
            failures += 1
            cooldowns += int(until is not None)
        elif kind in ("assigned", "passage_continuation_decision"):
            target = event["selected_xy"] if kind == "assigned" else event["target_xy"]
            if target is None:
                continue
            now = event["control_stamp"]
            if enforced:
                require(memory.available(robot, target, now), "Robot received a target under WAIT cooldown")
            if kind == "assigned":
                last_targets[robot] = target
                failed = recent_failures.pop(robot, None)
                if failed is not None:
                    quick_retries += int(0 <= now - failed["control_stamp"] <= 3.0
                                         and math.dist(target, failed["goal_xy"]) <= WAIT_RETRY_RADIUS_M)
    return dict(wait_retry_failures=failures, wait_retry_cooldown_candidates=cooldowns,
                wait_retry_activations=cooldowns if enforced else 0,
                wait_retry_quick_reassignments=quick_retries)
