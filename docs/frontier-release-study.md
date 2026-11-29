# Candidate starvation under shared frontier exclusion

The [frontier retry study](wait-retry-study.md) left
three of eight formal runs without a passage crossing.
In the 71901 observe run, the team had no candidate
frontiers for 27.0 s at the end despite 12 raw frontier
cells. In the 72001 cooldown run the same condition
lasted 24.25 s. Candidate filtering removed cells even
though the map still contained unexplored boundaries.

This experiment tracks when shared exclusion leaves the
clustered candidate pool empty. After four consecutive
simulated seconds with no candidates and at least one
raw point excluded by the blacklist, the adaptive arm
tries the existing filter again with a radius of
0.90 m. The standard radius is 1.80 m. The narrower
pool enters the regular candidate selection only when
it has at least one clustered candidate. The system
returns to the standard radius as soon as its pool has
candidates or the starvation condition ends.

The change uses the current scan map and recorded stuck
positions. Existing robot-level route exclusions and
laser safety checks continue to apply. The trial changes
only how the coordinator obtains candidate points.
Evaluation coverage uses the same fixed reference mask
for both arms, and the controller selects frontiers
without access to reference coverage.

The smoke pair uses seed 72001. The formal experiment
matches seeds 71901 and 72002 from previously evaluated
layouts and two seeds, 72101 and 72102, from a new
staggered-pocket layout. All trials use three robots
and a 120 s budget. Both arms freeze MAPPO, RGB and
DDPG checkpoints and alternate run order across seeds.
Both compute candidate availability under the narrower
radius. Only the adaptive arm acts on it.

The audit replays the starvation timer and geometric
filter. It checks each assignment made from the restored
pool. The report records coverage, crossings, path
length, stuck reports, laser threshold events, and
time without candidates. It also records how often the
restored pool produced an assignment.

Prepare the ROS workspace through patch 28.

```sh
python3 scripts/run_frontier_release_study.py smoke "$ROS_PROJECT" "$ACTOR" "$RGB" "$SMOKE_OUT"
python3 scripts/run_frontier_release_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT"
python3 scripts/run_frontier_release_study.py formal "$ROS_PROJECT" "$ACTOR" "$RGB" "$FORMAL_OUT" --audit-only
python3 scripts/report_frontier_release_study.py "$FORMAL_OUT" "$ANALYSIS_OUT"
```

Both smoke runs passed the data audits and completed
120 s. Their coverage was 84.47% with the standard
radius and 40.31% with the adaptive radius. The
candidate pool never entered the starvation condition
in either smoke run. These outcomes illustrate the
coverage variation possible when neither run uses the
new branch.
