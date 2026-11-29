"""Check whether shield-stall continuity breaks repeated WAIT-and-retry loops."""

from run_dynamic_passage_study import ARENA
from run_near_goal_swarm_study import schedule as tracking_schedule
from run_waypoint_visibility_study import run_study


SOURCE_TREE = "0b555c8c341939fe7673c4dacacb809148900c64"
MODES = ("reset", "shielded")
HOLDOUT = "offset_switchback"
HOLDOUT_SEEDS = (71901, 71902)


def schedule(stage):
    previous, known = tracking_schedule(stage)
    mode = dict(zip(("ddpg", "near_goal"), MODES))
    runs = [dict(run, stuck_continuity_mode=mode[run["local_tracking_mode"]],
                 local_tracking_mode="near_goal")
            for run in previous if stage == "smoke" or run["environment_seed"] in (71424, 71426)]
    geometries = {run["scene"]: known[run["scene"]] for run in runs}
    if stage == "formal":
        openings = [(-2.54, -1.43), (0.85, 1.76)]
        obstacles = [
            (ARENA[0], 0.16, openings[0][0], 0.36),
            (openings[0][1], 0.16, openings[1][0], 0.36),
            (openings[1][1], 0.16, ARENA[2], 0.36),
            (-3.0, 0.96, -1.55, 1.16), (1.95, 0.61, 2.15, 3.26),
            (-0.75, -3.22, -0.54, -0.52), (1.17, -2.22, 3.12, -2.02),
        ]
        geometries[HOLDOUT] = dict(arena=ARENA, obstacles=obstacles, openings=openings,
                                   wall_y=0.26, blocked_exit=None, spawn_y=4.1, spawn_yaw=-1.58)
        for repeat, seed in enumerate(HOLDOUT_SEEDS):
            order_modes = MODES if repeat == 0 else MODES[::-1]
            for order, arm in enumerate(order_modes, 1):
                runs.append(dict(runs[0], scene=HOLDOUT, environment_seed=seed, order=order,
                                 stuck_continuity_mode=arm, layout_group="holdout"))
    return runs, geometries


if __name__ == "__main__":
    run_study(SOURCE_TREE, schedule, ("smoke", "formal"), (
        "run_shield_stall_study", "audit_shield_stall", "run_near_goal_swarm_study", "audit_local_tracking"),
        __doc__)
