"""Compare robot-local A* failure cooldowns with the same corner-aware planner."""

from run_corner_path_study import schedule as corner_schedule
from run_waypoint_visibility_study import run_study


SOURCE_TREE = "8a464cbb31783d6b9c4a819e1f1860df94f2fdf5"
MODES = ("off", "cooldown")


def schedule(stage):
    corner_runs, layouts = corner_schedule("formal")
    templates = [run for run in corner_runs if run["waypoint_visibility_mode"] == "corner_safe"]
    if stage == "smoke":
        templates = [templates[1]]
    runs = []
    for index, template in enumerate(templates):
        order = MODES if index % 2 == 0 else MODES[::-1]
        for position, mode in enumerate(order, 1):
            runs.append(dict(template, order=position, unreachable_frontier_mode=mode))
    return runs, layouts


if __name__ == "__main__":
    run_study(SOURCE_TREE, schedule, ("smoke", "formal"), (
        "run_unreachable_frontier_study", "audit_unreachable_frontiers",
        "run_corner_path_study", "run_frontier_release_study", "audit_frontier_release",
        "run_wait_retry_study", "audit_wait_retry", "run_shield_stall_study", "audit_shield_stall",
        "run_near_goal_swarm_study", "audit_local_tracking"), __doc__)
