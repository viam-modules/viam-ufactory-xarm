#!/usr/bin/env python3
"""Plot one move's telemetry file.

Reads a file the xArm module writes per move (see "Move telemetry" in the
README) and saves a PNG beside it, or to --out. It also reads the UR module's
realtime_trajectory files, which share the sample key names; panels whose data
a file lacks are left out.

    python3 scripts/plot_telemetry.py <file.json> [--out plot.png] [--show]

Needs matplotlib.
"""

import argparse
import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt

# A joint counts as moving when its target spans more than this, in radians.
MOVING_THRESHOLD_RAD = 1e-3
# Consecutive samples further apart than this many typical spacings mark a
# gap: at 250 Hz, five spacings is 20 ms, well above the controller's jitter.
GAP_SPACINGS = 5


def gap_ends(samples):
    """Indexes of samples that follow a gap on the controller clock: a jump of
    more than GAP_SPACINGS typical spacings, or a clock that went backwards
    because the controller restarted."""
    ts = [s["timestamp_us"] for s in samples]
    deltas = [b - a for a, b in zip(ts, ts[1:])]
    forward = sorted(d for d in deltas if d > 0)
    if not forward:
        return []
    limit = GAP_SPACINGS * forward[len(forward) // 2]
    return [i + 1 for i, d in enumerate(deltas) if d < 0 or d > limit]


def sample_times_sec(samples):
    """Seconds from the start of the move on the host clock, or from the
    first sample on the controller clock when the file has no host times."""
    if samples and "host_recv_us" in samples[0]:
        return [s["host_recv_us"] / 1e6 for s in samples]
    t0 = samples[0]["timestamp_us"] if samples else 0
    return [(s["timestamp_us"] - t0) / 1e6 for s in samples]


def column(samples, key, joint):
    return [s[key][joint] if key in s else float("nan") for s in samples]


def moving_joints(samples, dof):
    joints = []
    for j in range(dof):
        target = column(samples, "target_positions_rad", j)
        if max(target) - min(target) > MOVING_THRESHOLD_RAD:
            joints.append(j)
    return joints or list(range(dof))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("file", type=Path)
    parser.add_argument("--out", type=Path, help="PNG to write; defaults to the input path with .png")
    parser.add_argument("--show", action="store_true", help="also open an interactive window")
    args = parser.parse_args()

    data = json.loads(args.file.read_text())
    samples = data.get("realtime_samples", [])
    sends = data.get("sends", [])
    if not samples:
        sys.exit(f"{args.file} has no realtime_samples")

    dof = data.get("dof") or len(samples[0]["positions_rad"])
    joints = moving_joints(samples, dof)
    t = sample_times_sec(samples)

    panels = ["position", "error", "velocity"]
    if sends:
        panels.append("late")
    if any("error_code" in s for s in samples):
        panels.append("status")
    fig, axes = plt.subplots(len(panels), 1, sharex=True, figsize=(12, 3 * len(panels)), squeeze=False)
    ax = dict(zip(panels, axes[:, 0]))

    planned = data.get("planned_trajectory", [])
    for j in joints:
        line = ax["position"].plot(t, column(samples, "positions_rad", j), label=f"j{j} actual")[0]
        ax["position"].plot(t, column(samples, "target_positions_rad", j), "--", color=line.get_color(),
                            label=f"j{j} target")
        if sends and planned:
            sent_t = [s["sent_us"] / 1e6 for s in sends]
            sent_p = [planned[s["step"]]["positions_rad"][j] for s in sends]
            ax["position"].step(sent_t, sent_p, ":", where="post", color=line.get_color(), alpha=0.6,
                                label=f"j{j} sent")
        error = [a - b for a, b in zip(column(samples, "target_positions_rad", j),
                                       column(samples, "positions_rad", j))]
        ax["error"].plot(t, error, color=line.get_color(), label=f"j{j}")
        ax["velocity"].plot(t, column(samples, "velocities_rad_per_sec", j), color=line.get_color(),
                            label=f"j{j}")

    ax["position"].set_ylabel("position (rad)")
    ax["error"].set_ylabel("target − actual (rad)")
    ax["velocity"].set_ylabel("velocity (rad/s)")

    if "late" in ax:
        ax["late"].plot([s["sent_us"] / 1e6 for s in sends], [(s["sent_us"] - s["intended_us"]) / 1e3 for s in sends], ".", ms=3)
        ax["late"].set_ylabel("send late (ms)")

    if "status" in ax:
        for key in ("error_code", "warn_code"):
            ax["status"].step(t, [s.get(key, float("nan")) for s in samples], where="post", label=key)
        ax["status"].set_ylabel("controller code")

    # Gaps are found on the controller clock and marked at the plotted time of
    # the sample that ends each one.
    for i in gap_ends(samples):
        for a in axes[:, 0]:
            a.axvline(t[i], color="red", alpha=0.4)

    for a in axes[:, 0]:
        a.grid(alpha=0.3)
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="upper right", fontsize="small", ncol=3)
    axes[-1, 0].set_xlabel("time from move start (s)")

    title = f"{data.get('resource_name', '')} {data.get('kind', '')} move, planner {data.get('planner', 'n/a')}, " \
            f"outcome {data.get('outcome', 'n/a')}"
    if data.get("error"):
        title += f": {data['error']}"
    title += f"\n{data.get('timestamp', '')}, {len(samples)} samples, rt_drops {data.get('rt_drops', 'n/a')}"
    fig.suptitle(title)
    fig.tight_layout()

    out = args.out or args.file.with_suffix(".png")
    fig.savefig(out, dpi=120)
    print(out)
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
