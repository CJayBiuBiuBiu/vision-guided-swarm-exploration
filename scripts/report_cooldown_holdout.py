"""Summarize predeclared held-out cooldown pairs, including incomplete progress."""

import argparse
from collections import defaultdict
from itertools import product
import json
import math
from pathlib import Path
from statistics import mean, stdev

from cooldown_holdout_plan import HOLDOUT_STAGES, SPAWNS, cooldown_schedule, geometries
from run_clearance_study import digest, preserve_json
from run_matched_vision_training import csv_rows, write_csv
from summarize_repeat64 import identify, read_runs


ARMS = ("off", "cooldown")
OUTCOMES = ("coverage_120_pct", "coverage_terminal_pct", "reached_90", "reached_97")
SAFETY = ("path_m", "near_collision_events", "near_collision_seconds", "recovery_attempts",
          "stuck_events", "pathless_waypoint_attempts", "pathless_waypoints_issued")


def runs_for(runs, allow_partial):
    manifest_path = runs / "experiment_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    stage = manifest["stage"]
    if stage not in HOLDOUT_STAGES or manifest["runs"] != list(cooldown_schedule(stage)):
        raise ValueError("Held-out schedule differs from the frozen protocol")
    expected = {(identify(run), run["case_label"]): run for run in manifest["runs"]}
    labels = tuple(sorted({run["case_label"] for run in manifest["runs"]}))
    records = list(read_runs(runs, labels))
    keys = {(identify(run), run["case_label"]) for run, _ in records}
    if len(keys) != len(records) or not keys <= expected.keys():
        raise ValueError("Unexpected or duplicate audited runs")
    if not allow_partial and keys != expected.keys():
        raise ValueError(f"Expected {len(expected)} audits, found {len(keys)}")
    for run, directory in records:
        case = expected[identify(run), run["case_label"]]
        if (any(run[key] != value for key, value in case.items())
                or run["checkpoint_sha256"] != manifest["inputs"]["legacy"][str(run["seed"])]
                or run["audited_blocked_waypoints"]):
            raise ValueError(f"Invalid run metadata or waypoint audit in {directory}")
    return manifest, records


def metrics_at(run, directory):
    samples = csv_rows(directory / "metrics.csv")
    budget = run["horizon"]
    eligible = [sample for sample in samples if float(sample["elapsed_sim_s"]) <= budget]
    if not eligible or float(samples[-1]["elapsed_sim_s"]) < budget:
        raise ValueError(f"Incomplete coverage curve in {directory}")
    short = next(sample for sample in reversed(eligible) if float(sample["elapsed_sim_s"]) <= 120)
    terminal = eligible[-1]
    time_to_target = {
        threshold: next((float(row["elapsed_sim_s"]) for row in eligible
                         if float(row["coverage_pct"]) >= threshold), None)
        for threshold in (90, 97)
    }
    row = {key: run[key] for key in ("scene", "environment_seed", "seed", "horizon",
                                    "first_crossing_s", "checkpoint_sha256", "coverage_mask_sha256",
                                    "pathless_waypoint_attempts", "pathless_waypoints_issued", "unreachable_selection_rejections",
                                    "unreachable_replan_rejections")}
    row.update(arm=run["unreachable_frontier_mode"],
               coverage_120_pct=float(short["coverage_pct"]),
               coverage_terminal_pct=float(terminal["coverage_pct"]),
               path_m=float(terminal["path_length_total_m"]),
               near_collision_events=int(terminal["near_collision_events"]),
               near_collision_seconds=float(terminal["near_collision_active_s"]),
               stuck_events=int(terminal["stuck_events"]),
               recovery_attempts=int(terminal["recovery_results"]))
    if row["first_crossing_s"] is not None and row["first_crossing_s"] > budget:
        row["first_crossing_s"] = None
    for threshold, stamp in time_to_target.items():
        row.update({f"reached_{threshold}": int(stamp is not None),
                    f"time_to_{threshold}_s": stamp,
                    f"capped_time_to_{threshold}_s": budget if stamp is None else stamp})
    return row, samples


def paired_test(differences):
    """Exact two-sided paired sign-flip test and Student-t interval for the mean."""
    from scipy.stats import t

    n = len(differences)
    total = sum(differences)
    deviation = stdev(differences)
    half_width = float(t.ppf(0.975, n - 1)) * deviation / math.sqrt(n)
    flips = sum(abs(sum(sign * x for sign, x in zip(signs, differences))) >= abs(total) - 1e-9
                for signs in product((-1, 1), repeat=n))
    center = total / n
    return dict(mean_difference=center, ci95_low=center - half_width, ci95_high=center + half_width,
                cohens_dz=center / deviation if deviation else None, p_exact=flips / (2 ** n))


def holm(tests):
    adjusted = 0.0
    for index, (_, result) in enumerate(sorted(tests.items(), key=lambda item: item[1]["p_exact"])):
        adjusted = max(adjusted, min(1.0, result["p_exact"] * (len(tests) - index)))
        result["p_holm"] = adjusted


def plot_coverage(traces, flow, output):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.ticker import PercentFormatter
    import numpy as np

    budget = traces[0][0]["horizon"]
    timeline = np.arange(0, budget + 1, 2)
    fig, axes = plt.subplots(2, 2, figsize=(9, 6.3), sharex=True, sharey=True)
    colors = {"off": "#58616F", "cooldown": "#007987"}
    for ax, scene in zip(axes.flat, flow):
        for arm in ARMS:
            curves = []
            for run, rows in traces:
                if (run["scene"], run["arm"]) != (scene, arm):
                    continue
                times = [float(row["elapsed_sim_s"]) for row in rows]
                values = np.asarray([float(row["coverage_pct"]) for row in rows])
                indices = np.searchsorted(times, timeline, side="right") - 1
                curves.append(np.where(indices < 0, 0, values[indices]))
            for line in curves:
                ax.plot(timeline, line, color=colors[arm], lw=0.65, alpha=0.26)
            ax.plot(timeline, np.mean(curves, axis=0), color=colors[arm], lw=1.6)
        ax.axhline(90, color="#8A5E46", lw=0.7, ls=":")
        ax.axvline(120, color="#9A9A9A", lw=0.65, ls="--")
        ax.set_xlim(0, budget)
        ax.set_ylim(0, 100)
        ax.set_title(scene[len("holdout_"):].replace("_", " ").capitalize(), loc="left", fontsize=10)
        ax.yaxis.set_major_formatter(PercentFormatter(100, decimals=0))
        ax.spines["right"].set_visible(False)
        ax.spines["top"].set_visible(False)
        ax.grid(False)
    fig.text(0.025, 0.53, "Explored area", rotation="vertical", va="center")
    fig.text(0.51, 0.11, "Simulation time (s)", ha="center")
    fig.legend(handles=[Line2D([], [], lw=1.7, color=colors[arm], label=label)
                        for arm, label in zip(ARMS, ("MAPPO control", "Frontier cooldown"))]
               + [Line2D([], [], color="#8A5E46", ls=":", label="90% target")],
               loc="lower center", bbox_to_anchor=(0.5, 0.015), ncol=3, frameon=False)
    fig.suptitle(f"Coverage on unseen layouts · {budget} s", y=0.97)
    fig.tight_layout(rect=(0.05, 0.14, 1, 0.92))
    fig.savefig(output, bbox_inches="tight")
    plt.close(fig)


def draw_layout(ax, geometry):
    from matplotlib.patches import Rectangle

    xmin, ymin, xmax, ymax = geometry["arena"]
    for x1, y1, x2, y2 in geometry["obstacles"]:
        ax.add_patch(Rectangle((x1, y1), x2 - x1, y2 - y1, facecolor="#4C565C", lw=0))
    ax.set(xlim=(xmin, xmax), ylim=(ymin, ymax), aspect="equal")
    ax.tick_params(labelsize=8)
    ax.grid(False)


def plot_design(layout_data, output):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    fig, axes = plt.subplots(2, 2, figsize=(7.8, 7.8))
    for (scene, geometry), ax in zip(layout_data.items(), axes.flat):
        draw_layout(ax, geometry)
        ax.set_title(scene[len("holdout_"):].replace("_", " ").capitalize(), loc="left", fontsize=10)
        for left, right in geometry["openings"]:
            ax.plot((left, right), (geometry["wall_y"],) * 2, color="#BE7840", lw=2)
        for x, y, yaw in SPAWNS:
            ax.arrow(x, y, 0.48 * math.cos(yaw), 0.48 * math.sin(yaw),
                     color="#007987", width=0.025, head_width=0.20, length_includes_head=True)
        ax.set_xlabel("x (m)", fontsize=8)
        ax.set_ylabel("y (m)", fontsize=8)
    fig.suptitle("Unseen Gazebo evaluation layouts", y=0.97)
    fig.legend(handles=[
        Line2D([], [], color="#4C565C", lw=4, label="Wall or obstacle"),
        Line2D([], [], color="#BE7840", lw=2, label="Divider opening"),
        Line2D([], [], color="#007987", lw=2, label="Initial robot heading"),
    ], loc="lower center", bbox_to_anchor=(0.5, 0.01), ncol=3, frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, 0.055, 1, 0.94))
    fig.savefig(output, bbox_inches="tight")
    plt.close(fig)


def plot_layouts(traces, layout_data, output):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(len(layout_data), 2, figsize=(7.6, 3.0 * len(layout_data)), squeeze=False)
    for (scene, geometry), row in zip(layout_data.items(), axes):
        seed = min(item["environment_seed"] for item, _ in traces if item["scene"] == scene)
        for arm, ax in zip(ARMS, row):
            item, samples = next((item, samples) for item, samples in traces
                                 if item["environment_seed"] == seed and item["arm"] == arm)
            draw_layout(ax, geometry)
            poses = [json.loads(sample["robot_positions_json"]) for sample in samples]
            for robot, color in zip(("robot1", "robot2", "robot3"), ("#037A87", "#CC702E", "#735A9C")):
                points = [pose[robot] for pose in poses if robot in pose]
                xs, ys = zip(*points)
                ax.plot(xs, ys, color=color, lw=1.1, alpha=0.92)
                ax.plot(xs[0], ys[0], "o", ms=3.8, color=color)
                ax.plot(xs[-1], ys[-1], "x", ms=4.2, color=color)
            ax.set_title(f"{scene[len('holdout_'):].replace('_', ' ').capitalize()} · {arm}")
    fig.tight_layout()
    fig.savefig(output, bbox_inches="tight")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--allow-partial", action="store_true")
    parser.add_argument("--layout-only", action="store_true")
    args = parser.parse_args()
    manifest, records = runs_for(args.runs, args.allow_partial or args.layout_only)
    if args.layout_only:
        args.output.mkdir(parents=True, exist_ok=True)
        plot_design(geometries(), args.output / "unseen_layouts.pdf")
        return
    traces = [metrics_at(run, directory) for run, directory in records]
    grouped = defaultdict(dict)
    for row, _ in traces:
        grouped[row["environment_seed"]][row["arm"]] = row
    pairs = []
    for seed, group in sorted(grouped.items()):
        if group.keys() != set(ARMS):
            continue
        off, on = (group[arm] for arm in ARMS)
        if any(off[key] != on[key] for key in ("horizon", "scene", "seed", "checkpoint_sha256",
                                               "coverage_mask_sha256")):
            raise ValueError(f"Paired inputs differ for environment seed {seed}")
        pairs.append(dict(environment_seed=seed, scene=off["scene"], training_seed=off["seed"],
                          **{key: on[key] - off[key] for key in (*OUTCOMES, *SAFETY)},
                          **{key: on[key] - off[key] for key in ("capped_time_to_90_s",
                                                                 "capped_time_to_97_s")}))
    args.output.mkdir(parents=True, exist_ok=True)
    if traces:
        write_csv(args.output / "run_diagnostics.csv", [row for row, _ in traces])
    if pairs:
        write_csv(args.output / "paired_differences.csv", pairs)
    full = len(records) == len(manifest["runs"])
    summary = dict(manifest_sha256=digest(args.runs / "experiment_manifest.json"),
                   planned_runs=len(manifest["runs"]), validated_runs=len(records),
                   completed_pairs=len(pairs), final=full)
    if pairs:
        paired_seeds = {row["environment_seed"] for row in pairs}
        for arm in ARMS:
            entries = [row for row, _ in traces if row["arm"] == arm
                       and row["environment_seed"] in paired_seeds]
            summary[arm] = {name: mean(row[name] for row in entries) for name in (
                *OUTCOMES, *SAFETY, "capped_time_to_90_s", "capped_time_to_97_s")}
            path = sum(row["path_m"] for row in entries)
            summary[arm]["near_collision_events_per_100m"] = (
                100 * sum(row["near_collision_events"] for row in entries) / path if path else None)
        by_layout = defaultdict(list)
        for row in pairs:
            by_layout[row["scene"]].append(row)
        summary["by_layout"] = {scene: dict(pairs=len(entries), **{
            field: mean(row[field] for row in entries) for field in (*OUTCOMES, *SAFETY)})
            for scene, entries in sorted(by_layout.items())}
    if full:
        tests = {key: paired_test([pair[key] for pair in pairs]) for key in OUTCOMES}
        holm(tests)
        summary["paired_tests"] = tests
        layout_data = geometries()
        plot_layouts(traces, layout_data, args.output / "layout_trajectories.pdf")
        plot_coverage(traces, layout_data, args.output / "coverage_curves.pdf")
    preserve_json(args.output / "summary.json", summary)


if __name__ == "__main__":
    main()
