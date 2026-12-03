"""Compare hard-stop and applied-speed triggers on the same archived motion."""

import argparse
from pathlib import Path
import sys

from replay_shield_stall_gates import replay
from run_clearance_study import digest, preserve_json
from run_policy_goal_retention import read_json_lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ros_project", type=Path)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.ros_project / "turtlebot_ddpg/scripts/voronoi_exploration"))
    from shield_stall import MIN_FORWARD_REQUEST_MPS, ShieldStall, shield_stall_sample

    trace = args.run / "decisions.jsonl"
    tracking = args.run / "local_tracking/robot2.jsonl"
    events, samples = read_json_lines(trace), read_json_lines(tracking)

    def gate(row):
        return shield_stall_sample("attenuated", row["sim_s"] - row["scan_s"], row["requested_mps"],
                                   row["linear_mps"], row["front_laser_m"], 0.20, 0.35)

    common = events, samples, "robot2", ShieldStall, MIN_FORWARD_REQUEST_MPS
    preserve_json(args.output, dict(
        trace_sha256=digest(trace), tracking_sha256=digest(tracking),
        shielded=replay(*common), attenuated=replay(*common, sample_gate=gate)))


if __name__ == "__main__":
    main()
