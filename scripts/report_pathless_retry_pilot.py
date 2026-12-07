"""Compare a robot-local frontier cooldown pilot with its archived control."""

import argparse
import json
from pathlib import Path

from report_coverage_horizon import analyse_horizon, phase_diagnostics
from run_clearance_study import digest, preserve_json
from run_frontier_release_study import schedule as passage_schedule
from run_matched_vision_training import write_csv
from run_wait_aligned_training import COVERAGE_HORIZON_STAGE, PATHLESS_RETRY_STAGE, schedule
from summarize_repeat64 import read_runs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("control", type=Path)
    parser.add_argument("pilot", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    paths = (args.control, args.pilot)
    manifests = [json.loads((path / "experiment_manifest.json").read_text()) for path in paths]
    base, pilot = manifests
    if any(manifest["stage"] != stage or manifest["runs"] != list(schedule(stage))
           for manifest, stage in zip(manifests, (COVERAGE_HORIZON_STAGE, PATHLESS_RETRY_STAGE))):
        raise ValueError("Invalid archived or pilot schedule")
    _, geometries = passage_schedule("formal")
    scene = pilot["runs"][0]["scene"]
    seed = str(pilot["runs"][0]["seed"])
    if (base["source_tree"] != pilot["source_tree"]
            or any(base["inputs"][name] != pilot["inputs"][name] for name in ("ddpg", "rgb"))
            or base["inputs"]["runtime_worlds"][scene] != pilot["inputs"]["runtime_worlds"][scene]
            or base["inputs"]["legacy"][seed] != pilot["inputs"]["legacy"][seed]):
        raise ValueError("Source, policy or world differs between pilot and control")
    rows, phases = [], []
    conditions = ("coverage_300s", "coverage_300s_cooldown")
    for label, path in zip(conditions, paths):
        (run, directory), = [item for item in read_runs(path, (label,))
                             if item[0]["environment_seed"] == 84021]
        if run["checkpoint_sha256"] != pilot["inputs"]["legacy"][seed]:
            raise ValueError("Run marker does not match the frozen actor")
        row, _ = analyse_horizon(run, directory, geometries[scene])
        phase_rows = list(phase_diagnostics(run, directory))
        row.update(unreachable_selection_rejections=run.get("unreachable_selection_rejections", 0),
                   unreachable_replan_rejections=run.get("unreachable_replan_rejections", 0),
                   pathless_waypoint_checks=sum(item["pathless_waypoint_checks"] for item in phase_rows))
        rows.append(row)
        phases.extend(dict(arm=label, **item) for item in phase_rows)
    control, changed = rows
    if control["coverage_mask_sha256"] != changed["coverage_mask_sha256"]:
        raise ValueError("Coverage masks differ")
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / "pilot_diagnostics.csv", rows)
    write_csv(args.output / "phase_diagnostics.csv", phases)
    preserve_json(args.output / "summary.json", dict(
        control_manifest_sha256=digest(args.control / "experiment_manifest.json"),
        pilot_manifest_sha256=digest(args.pilot / "experiment_manifest.json"),
        coverage_120s_difference_pp=changed["coverage_at_120s_pct"] - control["coverage_at_120s_pct"],
        coverage_300s_difference_pp=changed["coverage_at_300s_pct"] - control["coverage_at_300s_pct"],
        control_pathless_waypoint_checks=control["pathless_waypoint_checks"],
        pilot_pathless_waypoint_checks=changed["pathless_waypoint_checks"]))


if __name__ == "__main__":
    main()
