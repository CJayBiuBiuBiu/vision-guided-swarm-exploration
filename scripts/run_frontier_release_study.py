"""Compare standard shared exclusion with a narrower radius during candidate starvation."""

from run_dynamic_passage_study import ARENA
from run_wait_retry_study import schedule as prior_schedule
from run_waypoint_visibility_study import run_study


SOURCE_TREE = "14f1e7ee57b64a1f2b60b5940da3677387d80aa2"
MODES = ("observe", "narrow")
HOLDOUT = "staggered_pocket"


def schedule(stage):
    prior, known = prior_schedule("formal")
    layout = dict(known)
    if stage == "smoke":
        pairs = [("offset_pocket", 72001, "diagnostic")]
    else:
        openings = [(-2.88, -1.82), (0.71, 1.65)]
        obstacles = [
            (ARENA[0], 0.06, openings[0][0], 0.26),
            (openings[0][1], 0.06, openings[1][0], 0.26),
            (openings[1][1], 0.06, ARENA[2], 0.26),
            (-3.40, 0.76, -2.22, 0.96), (1.82, 0.57, 2.02, 2.85),
            (-1.81, -2.50, -1.60, -0.47), (-0.14, -1.89, 2.05, -1.69),
        ]
        layout[HOLDOUT] = dict(arena=ARENA, obstacles=obstacles, openings=openings,
                               wall_y=0.16, blocked_exit=None, spawn_y=4.10, spawn_yaw=-1.58)
        pairs = [("offset_switchback", 71901, "repeated"), ("offset_pocket", 72002, "repeated"),
                 (HOLDOUT, 72101, "holdout"), (HOLDOUT, 72102, "holdout")]
    runs = []
    for index, (scene, seed, group) in enumerate(pairs):
        order = MODES if index % 2 == 0 else MODES[::-1]
        for position, mode in enumerate(order, 1):
            runs.append(dict(prior[0], scene=scene, environment_seed=seed, order=position,
                             layout_group=group, wait_retry_mode="observe", frontier_release_mode=mode))
    return runs, {scene: layout[scene] for scene, _, _ in pairs}


if __name__ == "__main__":
    run_study(SOURCE_TREE, schedule, ("smoke", "formal"), (
        "run_frontier_release_study", "audit_frontier_release", "run_wait_retry_study", "audit_wait_retry",
        "run_shield_stall_study", "audit_shield_stall", "run_near_goal_swarm_study", "audit_local_tracking"),
        __doc__)
