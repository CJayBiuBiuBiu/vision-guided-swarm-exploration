"""Verify additional shield-stall detections against normal recovery reports."""

import re


STALL = re.compile(
    r"interrupted shield stall sim=([\d.]+) active_s=([\d.]+) idle_gaps=(\d+)"
    r" moved_m=([\d.]+) front_m=([\d.]+) requested_mps=([\d.]+)")


def audit_shield_stalls(run, events, logs, directory):
    from shield_stall import MIN_FORWARD_REQUEST_MPS

    mode = run["stuck_continuity_mode"]
    count = 0
    for robot, log in logs.items():
        if f"[{robot}] stuck continuity mode={mode}" not in log:
            raise ValueError(f"Unexpected stall mode for {robot} in {directory}")
        reports = [event["report_stamp"] for event in events
                   if event["event"] == "route_recovery" and event["robot"] == robot]
        for match in STALL.finditer(log):
            stamp, active, gaps, moved, front, requested = map(float, match.groups())
            times = [time for time in reports if abs(stamp - time) <= 0.25]
            if not (mode == "shielded" and active >= 3.0 - 1e-6 and gaps >= 1
                    and moved <= 0.15 and front <= 0.20 and requested >= MIN_FORWARD_REQUEST_MPS
                    and len(times) == 1):
                raise ValueError(f"Invalid interrupted shield stall for {robot} in {directory}")
            reports.remove(times[0])
            count += 1
    return dict(interrupted_shield_stalls=count)
