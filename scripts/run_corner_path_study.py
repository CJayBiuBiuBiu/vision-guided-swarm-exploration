"""Compare scan-map corner checks under the 120-second exploration budget."""

from run_frontier_release_study import HOLDOUT, schedule as release_schedule
from run_waypoint_visibility_study import run_study


SOURCE_TREE = "4780d9e792eaa855df48b34b0ac39f63183424d9"
SEEDS = (72101, 72102, 72103)
MODES = ("shorten", "corner_safe")


def schedule(stage):
    prior_runs, layouts = release_schedule("formal")
    template = next(run for run in prior_runs if run["scene"] == HOLDOUT and run["frontier_release_mode"] == "narrow")
    runs = []
    for index, seed in enumerate(SEEDS):
        order = MODES[::-1] if index % 2 == 0 else MODES
        for position, mode in enumerate(order, 1):
            runs.append(dict(template, environment_seed=seed, order=position,
                             waypoint_visibility_mode=mode, corner_path_study=True))
    return runs, {HOLDOUT: layouts[HOLDOUT]}


if __name__ == "__main__":
    run_study(SOURCE_TREE, schedule, ("formal",), (
        "run_corner_path_study", "run_frontier_release_study", "audit_frontier_release",
        "run_wait_retry_study", "audit_wait_retry", "run_shield_stall_study", "audit_shield_stall",
        "run_near_goal_swarm_study", "audit_local_tracking"), __doc__)
