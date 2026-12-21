"""Separate doorway image availability from the scan, gain and ranking checks."""

import argparse
import base64
from collections import Counter
import json
import math
from pathlib import Path
import zlib

import numpy as np

from run_clearance_study import digest, preserve_json
from run_policy_goal_retention import read_json_lines


def decode_frames(rows):
    return tuple((row["stamp"], None if "widths" not in row else (
        np.asarray(row["xy"]), row["yaw"],
        np.frombuffer(zlib.decompress(base64.b64decode(row["widths"])), dtype="<f8").reshape(row["shape"])))
        for row in rows)


def inspect_camera(frames, stamp, origin, gate):
    from active_passage import fresh_score
    from rgb_passage import MAX_IMAGE_AGE_S, MAX_POSE_DRIFT_M, bearing_sample, projected_width_score

    usable = [(t, f) for t, f in frames if f is not None and 0 <= stamp - t <= MAX_IMAGE_AGE_S
              and np.linalg.norm(origin - f[0]) <= MAX_POSE_DRIFT_M]
    if len(usable) != 2:
        return "fewer_than_two_recent_measurements", None
    if any(bearing_sample(f[0], f[1], gate) is None for _, f in usable):
        return "outside_sampled_bearing", None
    if any(projected_width_score(f, gate) is None for _, f in usable):
        return "no_valid_width_profile", None
    score, _ = fresh_score(frames, stamp, origin, gate)
    return ("paired_measurement", score) if score is not None else ("frames_disagree", None)


def run_report(directory, geometry, first_crossing, horizon):
    from doorway_traversal import approach_plan, observed_doors
    from exploration_coordinator import GRID_RES, Coordinator, astar_grid, configure_world
    from passage_information import MIN_GAIN_CELLS, restore_map, unknown_corridor_cells
    from waypoint_visibility import passage_clearance_grid

    configure_world("passage_audit")
    locate = Coordinator.__new__(Coordinator)._cell_index
    events = read_json_lines(directory / "decisions.jsonl")
    time_limit = horizon if first_crossing is None else first_crossing
    observation = Counter()
    eligibility = Counter()
    first = {}
    pre_scan = {}
    for event in events:
        if event["event"] != "door_rgb_sample" or event["elapsed_sim_s"] > time_limit:
            continue
        origin = np.asarray(event["xy"])
        grid, xs, ys = restore_map(event["map"])
        start = locate(*origin)
        padded = passage_clearance_grid(grid, start)
        frames = decode_frames(event["frames"])
        doors = list(observed_doors(grid, xs, ys, start, GRID_RES))
        normal_y = -1 if origin[1] > geometry["wall_y"] else 1
        for gate_index, opening in enumerate(geometry["openings"]):
            truth = np.array([np.mean(opening), geometry["wall_y"]])
            if math.dist(origin, truth) > 3.0:
                continue
            label, centre_score = inspect_camera(frames, event["stamp"], origin, truth)
            observation[label] += 1
            matched = [(point, normal, exit_point) for _, point, normal, exit_point in doors
                       if opening[0] <= point[0] <= opening[1] and normal.tolist() == [0, normal_y]
                       and abs(point[1] - truth[1]) <= 2 * GRID_RES]
            if not matched and centre_score is not None and normal_y < 0:
                gain = unknown_corridor_cells(grid, xs, ys, origin, truth, centre_score)
                if gain >= MIN_GAIN_CELLS:
                    pre_scan.setdefault(gate_index, dict(
                        time_s=event["elapsed_sim_s"], robot=event["robot"], tested_centre_xy=truth.tolist(),
                        origin_xy=origin.tolist(), score=centre_score, gain_cells=gain,
                        discovered_scan_candidates=0))
            for gate, normal, exit_point in matched:
                label, score = inspect_camera(frames, event["stamp"], origin, gate)
                layout = approach_plan(padded, xs, ys, start, gate, normal, locate, astar_grid, GRID_RES)
                cools = any(event["stamp"] < r["expires"] and math.dist(gate, r["gate"]) <= .65
                            for r in event["recent_gates"])
                reasons = []
                if event["goal"] is None or event["goal_id"] is None:
                    reasons.append("no_frontier")
                if event["active_door"] is not None:
                    reasons.append("door_in_progress")
                if event["in_depth_or_passage"]:
                    reasons.append("other_intervention")
                if event["clearance_m"] is None or event["clearance_m"] <= .25:
                    reasons.append("clearance")
                if cools:
                    reasons.append("cooldown")
                if layout is None:
                    reasons.append("no_padded_approach")
                gain, axial_gain = None, None
                if score is None:
                    reasons.append(label)
                else:
                    gain = unknown_corridor_cells(grid, xs, ys, origin, gate, score)
                    if layout is not None:
                        axial_gain = unknown_corridor_cells(grid, xs, ys, layout[0], gate)
                    if score["clear_to_m"] < math.dist(origin, exit_point):
                        reasons.append("image_range_short")
                    if gain < MIN_GAIN_CELLS:
                        reasons.append("low_projected_gain")
                for tag in reasons or ["eligible_before_ranking"]:
                    eligibility[tag] += 1
                if score is not None:
                    key = (gate_index, "eligible" if not reasons else "+".join(reasons))
                    first.setdefault(key, dict(time_s=event["elapsed_sim_s"], robot=event["robot"],
                                               gate_xy=gate.tolist(), origin_xy=origin.tolist(),
                                               normal=normal.tolist(), score=score, gain_cells=gain,
                                               entry_axis_unknown_cells=axial_gain, reasons=reasons,
                                               required_range_m=math.dist(origin, exit_point)))
    return dict(decisions_sha256=digest(directory / "decisions.jsonl"), window_end_s=time_limit,
                ground_truth_gate_observations=dict(observation), scan_candidate_checks=dict(eligibility),
                earliest_paired_cases=list(first.values()),
                paired_support_before_scan_candidate=list(pre_scan.values()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    plan_path = args.runs / "experiment_manifest.json"
    plan = json.loads(plan_path.read_text())
    results = []
    for run in plan["runs"]:
        seed, arm = run["environment_seed"], run["case_label"]
        marker = args.runs / f"eval_{run['seed']}_{arm}_{seed}.complete.json"
        saved = json.loads(marker.read_text())
        crossing = saved["result"]["first_crossing_s"]
        geometry = plan["historical_and_world_inputs"][run["scene"]]["geometry"]
        results.append(dict(seed=seed, arm=arm, first_crossing_s=crossing, **run_report(
            args.runs / saved["directory"], geometry, crossing, run["horizon"])))
    preserve_json(args.output, dict(manifest_sha256=digest(plan_path), runs=results))


if __name__ == "__main__":
    main()
