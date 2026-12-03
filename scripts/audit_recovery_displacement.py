"""Associate each guarded recovery with the measured motion and return to navigation."""

from collections import Counter, defaultdict
import re


OUTCOME = re.compile(
    r"recovery outcome=(\w+) start=([\d.]+) end=([\d.]+) distance=([\d.]+)")
RECOVERY_TIMESTAMP_SKEW_S = 0.15
COMMAND = re.compile(
    r"\[[\d.]+,\s*([\d.]+)\]:\s*\[(robot\d+)\] guarded recovery phase=(\w+) front=(\S+) "
    r"side=\S+ elapsed=([\d.]+) heading=([-\d.]+) forward=([\d.]+) turn=([-\d.]+)")


def recovery_outcomes(logs):
    for robot, log in logs.items():
        for match in OUTCOME.finditer(log):
            reason, start, end, distance = match.groups()
            yield dict(robot=robot, reason=reason, start_s=float(start), end_s=float(end),
                       displacement_m=float(distance))


def audit_displacement(run, events, metrics, logs, directory):
    from route_recovery import (
        EXTENDED_RECOVERY_DURATION_S, FAILED_ROUTE_RADIUS_M, GUARDED_RECOVERY_DURATION_S,
        MIN_RECOVERY_PROGRESS_M,
    )

    mode = run["recovery_motion_mode"]
    adaptive = mode == "displacement"
    limit = EXTENDED_RECOVERY_DURATION_S if adaptive else GUARDED_RECOVERY_DURATION_S

    def require(condition, message):
        if not condition:
            raise ValueError(f"{message} in {directory}")

    require(events[0]["recovery_motion_mode"] == mode and all(
        f"[{robot}] recovery motion mode={mode}" in log for robot, log in logs.items()),
        "Recovery motion configuration differs")
    entry = run.get("recovery_entry_mode")
    commands = {}
    if entry is not None:
        launch = (directory / "launch.log").read_text(errors="replace")
        by_robot = defaultdict(list)
        for stamp, robot, phase, front, elapsed, heading, forward, turn in COMMAND.findall(launch):
            by_robot[robot].append((float(stamp), phase, front, float(elapsed), float(heading),
                                    float(forward), float(turn)))
        for robot, log in logs.items():
            require(f"[{robot}] recovery entry mode={entry}" in log, "Recovery entry mode differs")
            commands[robot] = by_robot[robot]
            for _, phase, front, elapsed, heading, forward, turn in commands[robot]:
                if forward > 0:
                    require(phase == "escape" and (float(front) >= 0.35 if entry == "clear" else float(front) > 0.20)
                            and elapsed >= 0.6499 and heading >= 0.3499
                            and forward <= 0.1501 and turn == 0,
                            "Recovery moved without the configured forward clearance")
                else:
                    require(abs(turn) <= 0.8001 and (phase != "stale" or turn == 0),
                            "Rotation exceeded the recovery guard or used a stale scan")
    pending = defaultdict(list)
    resumed = {}
    for event in events:
        if event["event"] == "route_recovery":
            pending[event["robot"]].append(event)
        elif event["event"] == "route_recovery_resume":
            resumed[(event["robot"], event["report_stamp"])] = event

    counts = Counter()
    outcomes = list(recovery_outcomes(logs))
    cleared_times = []
    distance_sum = 0.0
    for outcome in outcomes:
        robot, reason = outcome["robot"], outcome["reason"]
        start, end, distance = (outcome[key] for key in ("start_s", "end_s", "displacement_m"))
        require(pending[robot], "Recovery outcome has no matching stuck report")
        report = pending[robot].pop(0)
        # The explorer and coordinator can observe adjacent /clock updates.
        require(abs(report["report_stamp"] - start) <= RECOVERY_TIMESTAMP_SKEW_S,
                "Logged recovery start differs from the stuck report")
        duration = end - start
        require(0 < duration <= limit + 0.20, "Recovery duration exceeded the run limit")
        if reason == "fixed_duration":
            require(not adaptive and duration >= limit - 1e-5, "Invalid fixed recovery outcome")
        elif reason == "cleared_region":
            require(adaptive and distance >= FAILED_ROUTE_RADIUS_M - 1e-6,
                    "Recovery ended without clearing the failed-route radius")
        elif reason == "insufficient_progress":
            require(adaptive and duration >= GUARDED_RECOVERY_DURATION_S - 1e-5
                    and distance <= MIN_RECOVERY_PROGRESS_M + 1e-6,
                    "Invalid early stop for insufficient progress")
            if entry == "clear":
                advancing = [stamp for stamp, _, _, _, _, speed, _ in commands[robot]
                             if start <= stamp < end and speed > 0]
                require(advancing and end - min(advancing) >= GUARDED_RECOVERY_DURATION_S - 0.01,
                        "Progress timer expired before enough time after the first forward command")
        else:
            require(adaptive and reason == "time_limit" and duration >= limit - 1e-5,
                    "Unexpected recovery outcome")
        release = resumed.pop((robot, report["report_stamp"]), None)
        if release is not None:
            require(release["result_stamp"] >= end - RECOVERY_TIMESTAMP_SKEW_S
                    and release["pause_until"] >= end - 0.001
                    and abs(release["displacement_m"] - distance) <= 1e-5,
                    "Navigation release differs from the logged completion")
        counts[reason] += 1
        counts["outside_region"] += distance >= FAILED_ROUTE_RADIUS_M - 1e-6
        distance_sum += distance
        if entry is not None and distance >= FAILED_ROUTE_RADIUS_M - 1e-6:
            cleared_times.append(end - (report["control_stamp"] - report["elapsed_sim_s"]))
        if entry is not None:
            require(any(start <= command[0] < end for command in commands[robot]),
                    "Completed recovery lacks command telemetry")

    require(not resumed, "Navigation released with no logged recovery completion")
    for reports in pending.values():
        for report in reports:
            require(float(metrics[-1]["elapsed_sim_s"]) - report["elapsed_sim_s"] <= limit + 0.25,
                    "A completed recovery is missing its outcome")
    # A displacement published next to the horizon can reach one log before the other.
    require(abs(int(metrics[-1]["recovery_results"]) - len(outcomes)) <= 1,
            "Recovery outcome count differs from the displacement counter")
    result = dict(motion_completions=len(outcomes), motion_logged_displacement_sum_m=distance_sum,
                motion_cleared_region=counts["outside_region"],
                motion_insufficient_progress=counts["insufficient_progress"],
                motion_time_limit=counts["time_limit"],
                motion_early_releases=sum(event["event"] == "route_recovery_resume" for event in events))
    if entry is not None:
        first = min(cleared_times, default=None)
        gain = None
        if first is not None and first + 30.0 <= run["horizon"]:
            measured = [(float(row["elapsed_sim_s"]), float(row["coverage_pct"])) for row in metrics]
            before = max((time, coverage) for time, coverage in measured if time <= first)
            later = max((time, coverage) for time, coverage in measured if time <= first + 30.0)
            gain = later[1] - before[1]
        result.update(motion_first_cleared_s=first, motion_gain_30s_after_first_cleared_pp=gain)
    return result
