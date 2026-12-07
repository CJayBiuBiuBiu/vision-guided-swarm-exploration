"""Freeze an unseen-layout ablation of robot-local unreachable-frontier cooldown."""

from run_dynamic_passage_study import ARENA


THREE_HUNDRED_STAGE = "opening_cooldown_holdout_300s"
NINE_HUNDRED_STAGE = "opening_cooldown_holdout_900s"
HOLDOUT_STAGES = (THREE_HUNDRED_STAGE, NINE_HUNDRED_STAGE)
TRAINING_SEEDS = (62600, 62601, 62602)
LAYOUTS = {
    "holdout_long_corridor": (
        0.20, ((-3.45, -2.60), (0.75, 1.85)),
        ((-4.80, 1.35, -0.40, 1.55), (0.40, 2.40, 3.00, 2.60),
         (-2.20, -4.85, -2.00, -1.05), (2.25, -3.95, 2.45, -0.95))),
    "holdout_linked_rooms": (
        -0.35, ((-2.95, -1.95), (2.70, 3.55)),
        ((-1.10, 0.10, -0.90, 2.85), (1.70, 1.90, 4.80, 2.10),
         (-4.80, -2.85, -0.50, -2.65), (0.50, -4.00, 0.70, -1.15),
         (2.00, -3.10, 4.80, -2.90))),
    "holdout_narrow_turn": (
        0.60, ((-1.90, -1.20), (2.70, 3.58)),
        ((-3.95, 1.25, -2.05, 1.45), (1.15, 0.75, 1.35, 2.95),
         (-2.60, -0.70, 0.40, -0.52), (2.35, -3.35, 2.55, -0.55))),
    "holdout_loop_dead_end": (
        0.05, ((-3.35, -2.45), (0.65, 1.55), (3.00, 3.80)),
        ((-3.35, 0.85, -3.15, 3.35), (-3.15, 0.85, -1.40, 1.05),
         (-1.60, 1.45, -1.40, 3.35), (0.20, 2.60, 2.60, 2.80),
         (-2.25, -3.55, -0.15, -3.35), (-2.25, -3.35, -2.05, -1.30),
         (1.15, -2.70, 3.75, -2.50))),
}
SPAWNS = ((-1.65, 4.15, -1.57), (0.0, 4.15, -1.57), (1.65, 4.15, -1.57))


def geometries():
    xmin, ymin, xmax, ymax = ARENA
    layouts = {}
    for name, (wall, gaps, interior) in LAYOUTS.items():
        edges = (xmin, *(x for gap in gaps for x in gap), xmax)
        divider = [(edges[i], wall - 0.1, edges[i + 1], wall + 0.1)
                   for i in range(0, len(edges), 2)]
        rectangles = divider + list(interior)
        if (any(not (xmin <= left < right <= xmax and ymin <= bottom < top <= ymax)
                for left, bottom, right, top in rectangles)
                or any(right - left < 0.55 for left, right in gaps)
                or any(left - 0.3 <= x <= right + 0.3 and bottom - 0.3 <= y <= top + 0.3
                       for x, y, _ in SPAWNS for left, bottom, right, top in rectangles)):
            raise ValueError(f"Invalid held-out geometry or spawn in {name}")
        layouts[name] = dict(arena=ARENA, obstacles=rectangles, openings=list(gaps), wall_y=wall,
                             spawn_y=SPAWNS[0][1], spawn_yaw=SPAWNS[0][2])
    return layouts


def cooldown_schedule(stage):
    budget = 300 if stage == THREE_HUNDRED_STAGE else 900
    if stage == THREE_HUNDRED_STAGE:
        # Interleave layouts so early completed blocks cover different maps.
        blocks = [(scene, seed) for seed in TRAINING_SEEDS for scene in LAYOUTS]
    else:
        blocks = list(zip(LAYOUTS, (62600, 62601, 62602, 62600)))
        blocks += [("holdout_loop_dead_end", 62601)]
    for index, (scene, training_seed) in enumerate(blocks):
        environment_seed = 87200 + index if budget == 300 else 87900 + index
        modes = ("off", "cooldown") if index % 2 == 0 else ("cooldown", "off")
        for mode in modes:
            yield dict(stage="eval", seed=training_seed, cue="lidar", rule_cue="lidar",
                       layout="passage_audit", scene=scene, strategy="cancel", wait_mode="cancel",
                       environment_seed=environment_seed, horizon=budget, budget=64,
                       case_label=f"holdout_{budget}_{mode}",
                       opening_probe_mode="wait_retry", opening_probe_lookahead_m=0.85,
                       local_tracking_mode="near_goal", wait_retry_mode="post_probe_cooldown",
                       stuck_continuity_mode="attenuated", recovery_motion_mode="displacement",
                       recovery_entry_mode="stop", unreachable_frontier_mode=mode)
