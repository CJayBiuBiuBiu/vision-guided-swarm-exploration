# Validation of visual guidance, training and baselines

The target is a measurable contribution from complementary vision in
closed-loop exploration. The evidence must show a change in navigation
and an improvement in the relevant outcome on reserved cases. An
offline score and a result from one map only diagnose the pipeline.

## 1. Closed-loop visual contribution

Hold the MAPPO checkpoint, DDPG, scan map, camera schedule, launch
settings and simulation seed fixed in each block. The three conditions
use LiDAR decisions, registered camera evidence, and spatially
misregistered camera evidence. In the third condition the RGB passage
branch sees a horizontal mirror. The depth limiter sees image columns
shifted by half the frame width. The transformations are controls for
content that is unrelated to the true direction. They apply only in the
traced Gazebo conditions. The LiDAR shield remains active in every arm.
The RGB clearance encoder never supplies the MAPPO or rule scores in
this study.

The doorway arm uses the existing information-gain inspection and
continuation strategy. The primary outcome is time until a robot crosses
through a door and reaches the far side. Runs without a crossing
contribute the full horizon to this comparison, and the number of
crossing robots is reported separately. The audit traces camera-guided
redirects through assignment, crossing and arrival. The low-box arm
uses the existing depth velocity limiter. Physical contact episodes
are the primary outcome. The audit also counts camera-triggered
command reductions while LiDAR permits full speed. Clear scenes assess
false or unnecessary intervention. Coverage, stalls, near-clearance
events and total travel are reported for both scene families.
Near-clearance and physical contact are separate outcomes.

The first six runs test one previously used scene from each family.
They verify instrumentation. The frozen confirmation schedule uses
12 new doorway cases, 12 new low-box cases and two clear reference
cases. Each case runs three conditions in rotated order. Test results
are compared against both controls. A claim of coverage improvement
requires a positive paired coverage effect. A claim of safer exploration
requires reduced contacts and reporting the associated coverage change.
Slower or stalled navigation remains a limitation even if contacts fall.
The comparison tests camera contribution with one frozen high-level
policy. The model and protocol are held fixed through the confirmation.

[Diagnostic plan](../ros_gazebo/experiments/2026-12-14-visual-causal/smoke_manifest.json)
· [Confirmation plan](../ros_gazebo/experiments/2026-12-14-visual-causal/confirmation_manifest.json).

### Diagnostic results

All six diagnostics passed the runtime and replay audits. Coverage uses
the last sample at or before the declared horizon.

| Case | Cue | Coverage | Door crossing | Low-box contacts |
| --- | --- | ---: | ---: | ---: |
| Door, 120 s | LiDAR | 53.76% | 116.75 s | |
| Door, 120 s | Registered | 46.24% | No crossing | |
| Door, 120 s | Misregistered | 70.02% | 40.76 s | |
| Low boxes, 60 s | LiDAR | 17.22% | | 4 |
| Low boxes, 60 s | Registered | 26.92% | | 0 |
| Low boxes, 60 s | Misregistered | 15.61% | | 0 |

The registered doorway arm changed two goals. One reached a near-side
goal. MAPPO cancelled the second about six seconds after assignment.
No registered visual redirect reached the far side. The misregistered
trial crossed during a regular assignment. In the low-box case the
registered limiter reduced 46 commands while the LiDAR shield permitted
full speed. Both visual arms recorded zero box contacts. LiDAR
near-clearance entries were 83, 98 and 48 for LiDAR, registered and
misregistered, respectively. These are clearance telemetry events,
distinct from physical impacts. The diagnostics establish that the
controls and intervention traces work. They leave the incremental
benefit of accurate visual cues open.

[Diagnostic contrasts](../ros_gazebo/experiments/2026-12-14-visual-causal/smoke_paired_differences.csv).

### Confirmation results

All 78 trials passed auditing. The doorway and low-box results each
include 12 matched cases. Two clear reference cases complete the schedule.

| Outcome | LiDAR | Registered | Misregistered |
| --- | ---: | ---: | ---: |
| Doorway runs with a crossing | 8/12 | 7/12 | 4/12 |
| Mean doorway coverage | 70.20% | 70.91% | 62.32% |
| Total low-box contact episodes | 162 | 15 | 9 |
| Mean low-box coverage | 33.18% | 35.91% | 41.66% |

In the registered doorway arm, 18 of 24 camera-guided goal changes
ended in arrival. None of those assignments included a first crossing.
The registered arm provided no clear improvement in first-crossing time
against either control. In the low-box cases, it reduced contacts
relative to LiDAR by a mean of 12.25 episodes per case (95% confidence
interval 6.67 to 17.83 fewer). The misregistered arm also reduced
contacts, so this comparison leaves the benefit of correctly aligned
visual information unresolved. The visual validation remains open.

[Confirmation summary](../ros_gazebo/experiments/2026-12-14-visual-causal/confirmation_summary.json)
· [Paired differences](../ros_gazebo/experiments/2026-12-14-visual-causal/confirmation_paired_differences.csv).

## 2. Independent policy training

Train the selected complementary cue and the LiDAR reference from
independent, paired initializations with matched transition budgets.
Use at least five independent training seeds, with separate validation
and reserved evaluation layouts and seeds. Share the action mask
between training and inference. Choose endpoints only from the
validation protocol. Record learning curves and compare successive
training budgets to check whether the validation result stabilizes.
Train the learning baselines under the same budget and observation
rules wherever their interfaces permit. Keep the evaluation seed list
fixed after the method and endpoints are frozen.

## 3. Competitiveness on held-out environments

Compare the complete selected system, its LiDAR control, Nearest
Frontier, Gain–Cost Utility, and a reproducible published exploration
baseline. Give common-controller methods the same maps, seeds,
local controller, and time budgets. Document any sensor or interface
adapter that changes a published baseline. Report 120-second coverage,
300- and 900-second coverage and the time and probability of reaching
90% and 97%. Keep all paired cases, including failures and regressions.
Summarize independent training lineages before pooling repeat rollouts.
Only claim an advantage for the outcomes whose matched results support
it on the reserved domain.

```sh
python3 scripts/run_visual_causal_study.py smoke "$ROS_PROJECT" "$ACTOR" "$RGB" "$SMOKE_RUNS"
python3 scripts/run_visual_causal_study.py smoke "$ROS_PROJECT" "$ACTOR" "$RGB" "$SMOKE_RUNS" --audit-only
python3 scripts/report_visual_causal_study.py "$SMOKE_RUNS" "$SMOKE_ANALYSIS"
python3 scripts/run_visual_causal_study.py confirmation "$ROS_PROJECT" "$ACTOR" "$RGB" "$CONFIRMATION_RUNS"
python3 scripts/run_visual_causal_study.py confirmation "$ROS_PROJECT" "$ACTOR" "$RGB" "$CONFIRMATION_RUNS" --audit-only
python3 scripts/report_visual_causal_study.py "$CONFIRMATION_RUNS" "$CONFIRMATION_ANALYSIS"
```

Build through patch 46 and source that workspace. Use the frozen actor
and encoder hashes in each manifest. Run only one formal Gazebo stage
at a time. Use a separate output directory for each stage. Repeating the
command accepts the audited results and resumes at the next missing trial.
