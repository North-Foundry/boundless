#!/usr/bin/env python3
r"""Write the prepared execution release matrix into a scratch directory.

From the repository root:

    benchmark_dir=$(mktemp -d)
    definitions="$benchmark_dir/definitions"
    python3 testing/benchmarks/generate_prepared_execution.py "$definitions"
    cargo build --release --locked -p boundless-benchmark
    for mode in latency throughput allocations; do
        target/release/boundless-benchmark run "$definitions" --worktree --no-save \
            --mode "$mode" --json > "$benchmark_dir/$mode.json" || break
    done

Results include environment metadata. The catalog pairs owned and prepared calls
on the same inputs. Prepared-only cases exercise limits, optional velocity
disablement and reclamation. The fault-reporting case intentionally constructs a
custom diagnostic during the call. The reclamation case times one drain after a
completed tick. Generated definitions and result files are scratch artifacts.
"""

import argparse
from pathlib import Path


def write_case(directory, workload, case, interface, dimensions, velocity=None):
    """Emit one native benchmark definition with a bounded release workload."""
    suite = "sampling" if workload.startswith("profiles.") else "cycle"
    suffix = "_no_velocity" if velocity is False else ""
    identity = f"{suite}_{case}_{dimensions}_{interface}{suffix}"
    velocity_parameter = "" if velocity is None else f"velocity = {str(velocity).lower()}\n"
    if suite == "sampling":
        description = "Samples one interior position, profile and commanded velocity."
    elif case == "reclaim":
        description = "Reclaims one owned timed movement after an untimed completing tick."
    else:
        description = "Measures one executor tick from a prebuilt fixture."
    definition = f"""schema = 1
title = "{suite} {case} {dimensions}D {interface}{suffix}"
description = "{description}"
workload_id = "{workload}"
workload_version = 1

[parameters]
case = "{case}"
interface = "{interface}"
axis_count = {dimensions}
{velocity_parameter}
[measurement]
warmup_operations = 128
iterations = 2048
repetitions = 7
batch_size = 128
logical_tick_ns = 1000000
execution_budget_ns = 250000
"""
    with (directory / f"{identity}.bldb").open("x", encoding="utf-8") as file:
        file.write(definition)


def main():
    """Author the complete sampling, execution, transition and exception matrix."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("directory", type=Path, help="empty scratch directory for the definitions")
    parser.add_argument(
        "--axis-sweep", action="store_true",
        help="generate only the matched one-tick scaling experiment through 64 axes",
    )
    arguments = parser.parse_args()
    directory = arguments.directory
    directory.mkdir(parents=True, exist_ok=True)
    if any(directory.iterdir()):
        parser.error("the definition directory must be empty")

    dimensions = (1, 3, 6, 12)
    sampling = "profiles.timed_movement_sampling"
    execution = "execution.prepared_cycle"
    if arguments.axis_sweep:
        for count in (1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 64):
            for interface in ("owned", "prepared"):
                write_case(directory, execution, "steady", interface, count)
                write_case(directory, execution, "validated", interface, count)
            write_case(directory, execution, "steady", "prepared", count, velocity=False)
        return
    for interface in ("owned", "prepared"):
        for case in ("uniform", "trapezoidal", "s_curve", "circular"):
            for count in dimensions:
                if case != "circular" or count >= 2:
                    write_case(directory, sampling, case, interface, count)
        for count in dimensions:
            write_case(directory, execution, "steady", interface, count)
            write_case(directory, execution, "validated", interface, count)
        for case in (
            "custom",
            "s_curve_phase",
            "linear_boundary",
            "line_to_arc",
            "arc_to_line",
            "activation",
            "completion",
            "group_boundary",
            "multiple",
            "final_completion",
            "validation_failure",
            "fault_reporting",
        ):
            write_case(directory, execution, case, interface, 3)
    for count in dimensions:
        write_case(directory, execution, "steady", "prepared", count, velocity=False)
    for case in (
        "event_capacity",
        "proposal_capacity",
        "retirement_capacity",
        "transition_limit",
        "reclaim",
    ):
        write_case(directory, execution, case, "prepared", 3)


if __name__ == "__main__":
    main()
