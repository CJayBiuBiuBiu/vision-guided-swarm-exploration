# Candidate starvation under shared frontier exclusion

The [frontier retry study](wait-retry-study.md) left
three of eight formal runs without a passage crossing.
In the 71901 observe run, the team had no candidate
frontiers for 27.0 s at the end despite 12 raw frontier
cells. In the 72001 cooldown run the same condition
lasted 24.25 s. Candidate filtering removed cells even
though the map still contained unexplored boundaries.

Applying the two radii to the last archived scan map
before the 71901 stall yielded zero eligible cells at
1.80 m and 11 at 0.90 m. The latter formed three
connected components with at least two cells. The
replay uses a snapshot from 92.278 s, before the
first logged empty candidate sample at 93.001 s.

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

The virtual machine shut down during the formal queue.
Three completed runs passed verification again after
restart. The 72002 standard run had an empty completion
file and damaged metrics and decision logs. The archive
keeps its original files and the resume error log.
The resumed queue repeated that condition with the same
seed and completed the pending pairs.

## Formal results

All eight runs completed the 120 s horizon and passed
the replay audit. Model, map and configuration inputs
matched within each pair.

| Measure | Standard radius | Adaptive radius |
| --- | ---: | ---: |
| Mean final coverage | 51.80% | 59.70% |
| Mean final coverage on the new layout | 55.30% | 62.91% |
| Runs with a passage crossing | 3/4 | 4/4 |
| Robots crossing, summed across runs | 5 | 5 |
| Mean team path length | 32.69 m | 34.53 m |
| Stuck reports | 27 | 17 |
| Laser near-collision threshold events | 2 | 4 |
| Assignments from a restored pool | 0 | 9 |

The adaptive arm finished ahead in all four pairs,
with a mean difference of 7.91 percentage points.
The best formal run covered 70.16% of its map.
All eight runs finished below 90%.

The narrower radius took effect on seeds 71901 and
72101. The restored pools produced four reached
goals out of nine assignments. On seed 71901, the
first crossing followed the second release. Coverage
rose from 50.66% to 59.69% in that pair. On seed
72101, the first crossing at 99.01 s preceded the
release at 113.26 s. The paired run crossed at
113.25 s. This timing rules out the release as the
reason for the earlier crossing on that seed.

The improvements on seeds 72002 and 72102 occurred
while both arms used the standard radius. The four
laser threshold events in the adaptive arm all
occurred on seed 72002 without a release. These
differences show the between-run variation under
the same control settings. We keep the release
opt-in based on this small sample.

[Experiment records](../ros_gazebo/experiments/2026-11-29-frontier-release/)
include the coverage curves, paired deltas, released
assignments and archive checksums.
