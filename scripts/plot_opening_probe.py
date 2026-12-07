"""Plot audited coverage trajectories for the opening probe pairs."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import PercentFormatter

from run_matched_vision_training import csv_rows
from summarize_repeat64 import read_runs


def plot(runs, output):
    manifest = json.loads((runs / "experiment_manifest.json").read_text())
    labels = tuple(dict.fromkeys(run["case_label"] for run in manifest["runs"]))
    horizon, = {run["horizon"] for run in manifest["runs"]}
    fixture = manifest["stage"] == "opening_post_crossing_fixture"
    legend = {
        "opening_execution": ("2.5 m lookahead", "0.85 m lookahead"),
        "opening_exit_retry": ("Observe retries", "Apply cooldown"),
        "opening_escape": ("Hard-stop detector", "Applied-speed detector"),
        "opening_recovery_window": ("Original recovery", "Clear entry and progress window"),
        "opening_region_followup": ("MAPPO control", "Region follow-up"),
        "opening_post_crossing_fixture": ("MAPPO control", "Region follow-up"),
    }.get(manifest["stage"], ("Probe off", "Probe enabled"))
    pairs = defaultdict(dict)
    for run, directory in read_runs(runs, labels):
        pairs[run["environment_seed"]][run["case_label"]] = (
            run, csv_rows(directory / "metrics.csv"))
    if len(pairs) * 2 != len(manifest["runs"]) or any(
            set(pair) != set(labels) for pair in pairs.values()):
        raise ValueError("Incomplete audited control and probe pairs")

    colors = dict(zip(labels, ("#555C66", "#006B77")))
    nrows = (len(pairs) + 1) // 2
    fig, panels = plt.subplots(nrows, 2, figsize=(9, 3.15 * nrows), sharex=True, sharey=True)
    for ax in list(panels.flat)[len(pairs):]:
        ax.set_visible(False)
    if len(pairs) > 1 and len(pairs) % 2:
        panels.flat[len(pairs) - 2].tick_params(labelbottom=True)
    for (seed, pair), ax in zip(sorted(pairs.items()), panels.flat):
        for label in labels:
            run, samples = pair[label]
            color = colors[label]
            times = [float(row["elapsed_sim_s"]) for row in samples]
            coverage = [float(row["coverage_pct"]) for row in samples]
            ax.plot(times, coverage, color=color, lw=1.6)
            if run["first_crossing_s"] is not None:
                ax.plot(run["first_crossing_s"], run["coverage_at_crossing_pct"],
                        marker="o", ms=4.5, color=color)
            trigger = run["fixture_start_s"] if fixture else run["first_opening_probe_s"]
            if trigger is not None:
                at_trigger = (run["fixture_initial_coverage_pct"] if fixture
                              else max((c for t, c in zip(times, coverage) if t <= trigger),
                                       default=coverage[0]))
                ax.plot(trigger, at_trigger, marker="D", ms=4.5,
                        markerfacecolor="white", markeredgecolor=color)
        scene = pair[labels[0]][0]["scene"].replace("_", " ").capitalize()
        ax.set_title(f"{scene} · Seed {seed}", loc="left", fontsize=10)
        ax.set_xlim(0, horizon + 0.25)
        ax.set_ylim(0, 100)
        tick = 15 if horizon <= 60 else 30
        ax.set_xticks(sorted(set(range(0, horizon + 1, tick)) | {horizon}))
        ax.set_yticks([0, 25, 50, 75, 90, 100])
        ax.yaxis.set_major_formatter(PercentFormatter(xmax=100, decimals=0))
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.grid(False)
    title = {
        "opening_recovery_window": "Coverage in matched recovery evaluations",
        "opening_region_followup": "Coverage in matched region follow-up evaluations",
        "opening_post_crossing_fixture": "Coverage from matched post-crossing starts",
    }.get(manifest["stage"], "Coverage in matched opening-probe evaluations")
    fig.suptitle(title, y=0.975, fontsize=14)
    fig.text(0.5, 0.14 if nrows == 1 else 0.12, "Simulation time (s)", ha="center")
    fig.text(0.025, 0.53, "Explored area", va="center", rotation="vertical")
    fig.legend(handles=[
        Line2D([], [], color=colors[labels[0]], lw=1.6, label=legend[0]),
        Line2D([], [], color=colors[labels[1]], lw=1.6, label=legend[1]),
        Line2D([], [], color="#3F4850", marker="o", linestyle="none", label="Confirmed crossing"),
        Line2D([], [], color=colors[labels[1]], marker="D", linestyle="none",
               markerfacecolor="white", label="Fixture start" if fixture else "First probe start"),
    ], loc="lower center", bbox_to_anchor=(0.5, 0.025), ncol=4, frameon=False, fontsize=9)
    fig.subplots_adjust(left=0.12, right=0.97, bottom=0.26 if nrows == 1 else 0.20,
                        top=0.84 if nrows == 1 else 0.88, hspace=0.36, wspace=0.16)
    fig.savefig(output, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    plot(args.runs, args.output)


if __name__ == "__main__":
    main()
