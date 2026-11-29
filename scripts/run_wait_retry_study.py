"""Compare observation and enforcement of a robot-local frontier cooldown."""

from run_dynamic_passage_study import ARENA
from run_shield_stall_study import schedule as prior_schedule
from run_waypoint_visibility_study import run_study


SOURCE_TREE = "6cdab139947efc6bae4cd6200cf3d31c389f7fa2"
MODES = ("observe", "cooldown")
HOLDOUT = "offset_pocket"


def schedule(stage):
    prior, known = prior_schedule("formal")
    geometries = {row["scene"]: known[row["scene"]] for row in prior}
    recipe = prior[0]
    if stage == "smoke":
        pairs = [("divided_rooms", 71424, "diagnostic")]
    else:
        openings = [(-2.70, -1.60), (0.55, 1.63)]
        obstacles = [
            (ARENA[0], 0.12, openings[0][0], 0.32),
            (openings[0][1], 0.12, openings[1][0], 0.32),
            (openings[1][1], 0.12, ARENA[2], 0.32),
            (-2.65, 0.80, -1.57, 1.01), (1.76, 0.63, 1.97, 3.14),
            (-2.01, -3.19, -1.80, -0.36), (-0.24, -1.52, 2.32, -1.31),
        ]
        geometries[HOLDOUT] = dict(arena=ARENA, obstacles=obstacles, openings=openings,
                                   wall_y=0.22, blocked_exit=None, spawn_y=4.10, spawn_yaw=-1.58)
        pairs = [("offset_approaches", 71426, "repeated"), ("offset_switchback", 71901, "repeated"),
                 (HOLDOUT, 72001, "holdout"), (HOLDOUT, 72002, "holdout")]
    runs = []
    for pair_index, (scene, seed, group) in enumerate(pairs):
        modes = MODES if pair_index % 2 == 0 else MODES[::-1]
        for order, mode in enumerate(modes, 1):
            runs.append(dict(recipe, scene=scene, environment_seed=seed, order=order,
                             layout_group=group, stuck_continuity_mode="reset", wait_retry_mode=mode))
    return runs, {scene: geometries[scene] for scene, _, _ in pairs}


if __name__ == "__main__":
    run_study(SOURCE_TREE, schedule, ("smoke", "formal"), (
        "run_wait_retry_study", "audit_wait_retry", "run_shield_stall_study",
        "audit_shield_stall", "run_near_goal_swarm_study", "audit_local_tracking"), __doc__)
