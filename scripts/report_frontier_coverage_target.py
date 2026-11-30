"""Report audited coverage at 120 seconds and the time to coverage thresholds."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from run_matched_vision_training import csv_rows, write_csv


def load_runs(study):
    for stage in ("diagnostic", "validation"):
        phase = study / stage
        manifest = json.loads((phase / "experiment_manifest.json").read_text())
        rows = csv_rows(phase / "summary.csv")
        if len(rows) != len(manifest["runs"]):
            raise ValueError(f"Run count differs in {phase}")
        for row, configuration in zip(rows, manifest["runs"]):
            if any(row[key] != str(value) for key, value in configuration.items()):
                raise ValueError(f"Configuration differs in {phase}")
            name = "_".join((row["scene"], row["environment_seed"], row["frontier_release_mode"]))
            marker = json.loads((phase / (name + ".complete.json")).read_text())
            trace = csv_rows(phase / marker["directory"] / "metrics.csv")
            elapsed = [float(sample["elapsed_sim_s"]) for sample in trace]
            coverage = [float(sample["coverage_pct"]) for sample in trace]
            if elapsed != sorted(elapsed) or coverage != sorted(coverage):
                raise ValueError(f"Nonmonotonic coverage trace in {phase / marker['directory']}")
            yield stage, row, elapsed, coverage


def summarize(runs):
    for stage, row, elapsed, coverage in runs:
        at_120 = max(i for i, t in enumerate(elapsed) if t <= 120.0)
        yield dict(stage=stage, seed=row["environment_seed"], horizon_s=row["horizon"],
                   coverage_120_pct=coverage[at_120], sample_time_120_s=elapsed[at_120],
                   first_crossing_s=row["first_crossing_s"], time_to_90_s=row["time_to_90_s"],
                   time_to_97_s=row["time_to_97_s"],
                   time_to_100_s=next((t for t, value in zip(elapsed, coverage) if value == 100), None),
                   final_coverage_pct=row["coverage_pct"],
                   stuck_events=row["stuck_events"], near_collision_events=row["near_collision_events"],
                   path_m=row["path_m"])


def plot(runs, output):
    plt.rcParams.update({"axes.grid": False, "axes.spines.top": False,
                         "axes.spines.right": False, "pdf.fonttype": 42})
    figure, (early, full) = plt.subplots(1, 2, figsize=(10, 4), sharey=True)
    for axis in (early, full):
        axis.axhline(90, color="#666666", linestyle=":", linewidth=1)
        axis.set(xlabel="Simulation time (s)", ylim=(0, 100))
    early.set(xlim=(0, 120), ylabel="Coverage (%)", title="First 120 seconds")
    full.set(xlim=(0, 600), title="Extended diagnostic")
    for (stage, row, elapsed, coverage), color in zip(runs, ("#345D85", "#50816C", "#9B572D")):
        seed = row["environment_seed"]
        label = f"{seed} · {stage}"
        early.step(elapsed, coverage, where="post", label=label, color=color)
        if stage == "diagnostic":
            full.step(elapsed, coverage, where="post", color=color)
        if row["time_to_90_s"]:
            hit = float(row["time_to_90_s"])
            index = elapsed.index(hit)
            if hit <= 120:
                early.scatter(hit, coverage[index], color=color, zorder=3)
            if stage == "diagnostic":
                full.scatter(hit, coverage[index], color=color, zorder=3)
    early.legend(loc="lower right", frameon=False, fontsize=8)
    figure.tight_layout()
    for extension in ("png", "pdf"):
        with (output / f"coverage_target.{extension}").open("xb") as stream:
            figure.savefig(stream, format=extension, dpi=220)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    runs = list(load_runs(args.study))
    args.output.mkdir(parents=True, exist_ok=False)
    write_csv(args.output / "coverage_thresholds.csv", list(summarize(runs)))
    plot(runs, args.output)


if __name__ == "__main__":
    main()
