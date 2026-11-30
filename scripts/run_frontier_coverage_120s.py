"""Repeat the 90 percent check with a fixed 120 second horizon."""

from run_frontier_release_study import HOLDOUT, SOURCE_TREE, schedule as release_schedule
from run_waypoint_visibility_study import run_study


def schedule(stage):
    release_runs, geometries = release_schedule("formal")
    chosen = [run for run in release_runs
              if run["scene"] == HOLDOUT and run["frontier_release_mode"] == "narrow"]
    return [dict(run, order=index) for index, run in enumerate(reversed(chosen), 1)], {
        HOLDOUT: geometries[HOLDOUT]}


if __name__ == "__main__":
    run_study(SOURCE_TREE, schedule, ("validation",), (
        "run_frontier_coverage_120s", "run_frontier_release_study", "audit_frontier_release",
        "run_wait_retry_study", "audit_wait_retry", "run_shield_stall_study", "audit_shield_stall",
        "run_near_goal_swarm_study", "audit_local_tracking"), __doc__)
