#!/usr/bin/env python3
"""Pair timing and allocation runs for the same streaming workload into CSV."""

import argparse
import csv
import json
import pathlib
import sys


def summarize(timing, allocation):
    """Keep planning and publication separate and preserve measured tick tails."""
    if timing["run"] != allocation["run"]:
        raise ValueError(f"non-reproducible result for {timing['case']}")
    time = timing["measurement"]
    memory = allocation["measurement"]
    heap = memory["heap_including_teardown"]
    if heap["net_requested_bytes"] != 0:
        raise ValueError(f"unbalanced allocation measurement for {timing['case']}")
    run = timing["run"]
    result = {
        **timing["case"],
        "capacity": timing["capacity"], "microbatch": timing["microbatch"],
        "variant": timing["variant"],
        "target_ms": timing["target_horizon_ms"], "commit_ms": timing["commit_horizon_ms"],
        "plan_cpu_ns": time["planning_thread_cpu_ns"],
        "plan_wall_ns": time["total_planning_wall_ns"],
        "blocks_per_s": round(time["blocks_per_planning_wall_second"], 1),
        "first_ns": time["time_to_first_executable_ns"],
        "first_blocks": run["first_available_after_blocks"],
        "trajectory_ns": run["trajectory_ns"], "batch_ns": timing["batch_trajectory_ns"],
        "trajectory_ratio": timing["trajectory_ratio_to_batch"],
        **run["counts"],
        "max_retained_bytes": memory["max_retained_at_operation_boundaries_bytes"],
        "peak_live_bytes": heap["peak_requested_growth_bytes"],
        "max_transient_bytes": max(phase["peak_transient_above_operation_return_bytes"]
                                   for phase in memory["phases"].values()),
        **{key: heap[key] for key in ("allocations", "reallocations", "deallocations")},
    }
    for phase in ("update", "publish", "tick_activation", "tick_steady", "tick_boundary"):
        latency = time["planning_update_latency"] if phase == "update" else time["phases"][phase]
        for field in ("median_ns", "p95_ns", "p99_ns", "max_observed_ns", "total_wall_ns"):
            result[f"{phase}_{field}"] = latency[field] if latency["operations"] else None
    return result


def offline(files):
    """Match original and current finite-batch timings by input, including duration checks."""
    plans = {}
    for path in files:
        with path.open(encoding="utf-8") as source:
            for line in source:
                row = json.loads(line)
                if row["phase"] == "plan" and row["mode"] == "timing":
                    key = json.dumps(row["case"], sort_keys=True)
                    if key in plans:
                        raise ValueError(f"duplicate batch case for {key}")
                    plans[key] = row
    return plans


def batch_rows(before, after):
    """Report warm timings and the separate startup observation for each revision."""
    if before.keys() != after.keys():
        raise ValueError("unmatched offline cases")
    for key, old in before.items():
        new = after[key]
        if old["trajectory_ns"] != new["trajectory_ns"]:
            raise ValueError(f"batch duration mismatch for {key}")
        result = dict(old["case"])
        for name, row in (("before", old), ("after", new)):
            measurement = row["measurement"]
            result[f"{name}_first_ns"] = row["first_plan"]["wall_ns"]
            result[f"{name}_cpu_ns"] = measurement["planning_thread_cpu_ns"]
            result[f"{name}_blocks_per_s"] = round(measurement["blocks_per_wall_second"], 1)
            for field, value in measurement["latency"].items():
                if field != "sorted_wall_ns":
                    result[f"{name}_{field}"] = value
        result["trajectory_ns"] = new["trajectory_ns"]
        yield result


def streaming_rows(files):
    """Reject duplicate or incomplete pairs instead of silently dropping observations."""
    pairs = {}
    for path in files:
        with path.open(encoding="utf-8") as source:
            for line in source:
                row = json.loads(line)
                key = (json.dumps(row["case"], sort_keys=True), row["capacity"], row["microbatch"],
                       row["variant"], row["target_horizon_ms"], row["commit_horizon_ms"])
                pair = pairs.setdefault(key, {})
                if row["mode"] in pair:
                    raise ValueError(f"duplicate observation for {key}")
                pair[row["mode"]] = row
    for pair in pairs.values():
        yield summarize(pair["timing"], pair["allocations"])


def main():
    """Summarize streaming measurements or supply --before for paired offline results."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="+", type=pathlib.Path)
    parser.add_argument("--before", action="append", type=pathlib.Path)
    args = parser.parse_args()
    rows = (batch_rows(offline(args.before), offline(args.files))
            if args.before else streaming_rows(args.files))
    writer = None
    for row in rows:
        if writer is None:
            writer = csv.DictWriter(sys.stdout, fieldnames=row, lineterminator="\n")
            writer.writeheader()
        writer.writerow(row)


if __name__ == "__main__":
    main()
