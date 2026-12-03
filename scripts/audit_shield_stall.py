"""Verify additional shield-stall detections against normal recovery reports."""

import re

from audit_recovery_displacement import recovery_outcomes

STALL = re.compile(
    r"interrupted shield stall sim=([\d.]+) active_s=([\d.]+) idle_gaps=(\d+)"
    r" moved_m=([\d.]+) front_m=([\d.]+) requested_mps=([\d.]+)")
ATTENUATION = re.compile(r"attenuated stall evidence sim=([\d.]+) applied_mps=([\d.]+) scan_age_s=([\d.]+)")


def audit_shield_stalls(run, events, logs, directory):
    from shield_stall import MIN_FORWARD_REQUEST_MPS

    mode = run["stuck_continuity_mode"]
    count = 0
    extra_outcomes = []
    for robot, log in logs.items():
        if f"[{robot}] stuck continuity mode={mode}" not in log:
            raise ValueError(f"Unexpected stall mode for {robot} in {directory}")
        reports = [event["report_stamp"] for event in events
                   if event["event"] == "route_recovery" and event["robot"] == robot]
        evidence = [tuple(map(float, match.groups())) for match in ATTENUATION.finditer(log)]
        tagged = list(STALL.finditer(log))
        if mode == "attenuated" and len(evidence) != len(tagged):
            raise ValueError(f"Missing applied-speed evidence for {robot} in {directory}")
        for index, match in enumerate(tagged):
            stamp, active, gaps, moved, front, requested = map(float, match.groups())
            times = [time for time in reports if abs(stamp - time) <= 0.25]
            qualifies = mode == "shielded" and front <= 0.20
            if mode == "attenuated":
                evidence_stamp, applied, scan_age = evidence[index]
                qualifies = (abs(evidence_stamp - stamp) <= 0.05 and scan_age <= 0.400001
                             and applied <= 0.10 * requested + 1e-6 and front <= 0.250001)
            if not (qualifies and active >= 3.0 - 1e-6 and gaps >= 1
                    and moved <= 0.15 and requested >= MIN_FORWARD_REQUEST_MPS
                    and len(times) == 1):
                raise ValueError(f"Invalid interrupted shield stall for {robot} in {directory}")
            reports.remove(times[0])
            count += 1
            if "recovery_motion_mode" in run:
                extra_outcomes.extend(outcome for outcome in recovery_outcomes({robot: log})
                                      if abs(outcome["start_s"] - times[0]) <= 0.15)
    result = dict(interrupted_shield_stalls=count)
    if "recovery_motion_mode" in run:
        result.update(stall_recoveries_completed=len(extra_outcomes),
                      stall_recoveries_cleared=sum(e["reason"] == "cleared_region" for e in extra_outcomes),
                      stall_recovery_max_displacement_m=max(
                          (e["displacement_m"] for e in extra_outcomes), default=None))
    return result
