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
