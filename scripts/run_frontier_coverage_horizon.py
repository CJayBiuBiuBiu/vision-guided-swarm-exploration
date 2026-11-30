"""Measure time to 90 percent coverage on the staggered-pocket layout."""

from run_frontier_release_study import HOLDOUT, SOURCE_TREE, schedule as release_schedule
from run_waypoint_visibility_study import run_study


def schedule(stage):
    release_runs, geometries = release_schedule("formal")
    seed = 72102 if stage == "diagnostic" else 72101
    chosen = next(run for run in release_runs
                  if run["environment_seed"] == seed and run["frontier_release_mode"] == "narrow")
    return [dict(chosen, horizon=600, order=1)], {HOLDOUT: geometries[HOLDOUT]}


if __name__ == "__main__":
    run_study(SOURCE_TREE, schedule, ("diagnostic", "replication"), (
        "run_frontier_coverage_horizon", "run_frontier_release_study", "audit_frontier_release",
        "run_wait_retry_study", "audit_wait_retry", "run_shield_stall_study", "audit_shield_stall",
        "run_near_goal_swarm_study", "audit_local_tracking"), __doc__)
