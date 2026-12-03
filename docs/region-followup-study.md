# Region follow-up after opening probes and local recovery

An opening probe can reach its target without sustained exploration of the area beyond it. The paired [recovery retest](recovery-window-retest.md) also showed that more completed recoveries can coincide with less coverage over 120 simulation seconds.

The experimental `region_followup_mode:=on` option starts a window after a completed opening probe or a recovery that clears the existing displacement threshold. It uses local scan-map frontiers within 2.8 m of the trigger position. After an opening probe, candidates must lie beyond the inferred opening plane. The coordinator excludes candidates within 1.2 m of a teammate's current goal and reserves eligible neighbouring frontiers while the chosen goal is active. It ranks goals by unknown-corridor cell count per estimated travel second. The estimate includes the length of a corner-aware A* route through observed free cells plus the initial turn and allows the frontier cell itself as the endpoint. The existing waypoint controller applies the LiDAR velocity guard. The window expires at 20 seconds or the evaluation horizon and allows up to three goals. It also releases the region if no feasible candidate remains, the route is blocked or no 0.15 m improvement in remaining route length occurs within five seconds.

The [frozen plan](../ros_gazebo/experiments/2026-12-03-region-followup/experiment_manifest.json) alternates the arm order across seeds 84011, 84000 and 84021. Both arms use the same 64-update LiDAR MAPPO checkpoints and DDPG actor, the same two evaluation layouts, 120 simulation seconds, the 0.85 m opening probe, and the original recovery entry from the previous comparison. Map coverage uses the fixed per-layout reference mask. Region selection uses the observed grid. The plan compares terminal coverage, the fraction of runs reaching 90%, crossing time, coverage in the first 30 seconds after crossing where observable, and near-collision events. Goal logs identify activations, retained targets and release causes.

## Reproduce

Prepare through patch 40 and source the built ROS workspace. Use the audited 64-update training root as `ALIGNED_RUNS`.

```sh
python3 scripts/run_wait_aligned_training.py opening_region_followup "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS"
python3 scripts/run_wait_aligned_training.py opening_region_followup "$ROS_PROJECT" "$ALIGNED_RUNS" "$RGB" "$RUNS" --audit-only
python3 scripts/summarize_opening_probe.py "$RUNS" "$ANALYSIS"
python3 scripts/plot_opening_probe.py "$RUNS" "$ANALYSIS/coverage.pdf"
```
