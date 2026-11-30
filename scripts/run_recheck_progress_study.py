"""Test bounded extensions of weak WAIT only when motion reduces the remaining path."""

from run_corner_path_study import schedule as corner_schedule
from run_waypoint_visibility_study import run_study


SOURCE_TREE = "f14d3570d800656b7e8c5e59f2a3d8e2be56229b"
MODES = ("off", "extend")


def schedule(stage):
    runs, layouts = corner_schedule("formal")
    controls = [run for run in runs if run["waypoint_visibility_mode"] == "corner_safe"]
    comparisons = []
    for index, control in enumerate(controls):
        order = MODES[::-1] if index % 2 == 0 else MODES
        for position, mode in enumerate(order, 1):
            comparisons.append(dict(control, order=position, recheck_progress_mode=mode))
    return comparisons, layouts


if __name__ == "__main__":
    run_study(SOURCE_TREE, schedule, ("formal",), (
        "run_recheck_progress_study", "run_corner_path_study",
        "run_frontier_release_study", "audit_frontier_release",
        "run_wait_retry_study", "audit_wait_retry", "run_shield_stall_study", "audit_shield_stall",
        "run_near_goal_swarm_study", "audit_local_tracking"), __doc__)
