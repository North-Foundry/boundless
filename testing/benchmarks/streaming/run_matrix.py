#!/usr/bin/env python3
"""Run independent timing and allocation processes for streaming comparison cases."""

import argparse
import datetime
import hashlib
import json
import os
import pathlib
import platform
import subprocess
import sys


LAWS = ("trapezoidal", "s_curve")
VARIANTS = ("naive", "incremental", "certified", "adaptive")
AXES = (1, 3, 6, 12, 32, 64)


def cases(profile):
    """Return a sparse matrix with size, dimensionality, workload and micro-batch sweeps."""
    if profile == "smoke":
        return [(1_000, 3, law, workload, 16, 1)
                for law in LAWS for workload in ("collinear", "cam", "long_range")]
    if profile == "overlap":
        # The matching 10,000-block case is already in the representative set.
        return [(blocks, 3, "trapezoidal", "collinear", 64, 8)
                for blocks in (1_000, 100_000, 1_000_000)]
    if profile == "scaling":
        return [(blocks, 3, law, "collinear", 16, 16)
                for law in LAWS for blocks in (1_000, 10_000, 100_000, 1_000_000)]
    return list(dict.fromkeys([
        *((1_000, axes, law, "collinear", 64, 1) for law in LAWS for axes in AXES),
        *((1_000, 3, law, workload, capacity, batch)
          for law in LAWS for workload in ("cam", "feeds", "stops", "long_range")
          for capacity, batch in ((16, 1), (64, 8), (256, 32))),
        *((10_000, 3, law, "collinear", capacity, batch)
          for law in LAWS for capacity, batch in ((16, 1), (64, 1), (64, 8), (256, 32), (1_024, 128), (4_096, 256))),
    ]))


def reference_durations(paths):
    """Use independently measured, matching offline batch durations where available."""
    durations = {}
    for path in paths:
        with path.open(encoding="utf-8") as source:
            for line in source:
                row = json.loads(line)
                if row.get("variant") != "batch" or row.get("phase") != "plan":
                    continue
                case = row["case"]
                key = (case["blocks"], case["axes"], case["law"], case["workload"])
                duration = row["trajectory_ns"]
                previous = durations.setdefault(key, duration)
                if previous != duration:
                    raise ValueError(f"conflicting offline durations for {key}")
    return durations


def sha256(path):
    """Hash the exact input or built executable named in the run manifest."""
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def query(command):
    """Record environment data when the relevant executable is available."""
    try:
        return subprocess.check_output(command, text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def main():
    """Retain successful rows and preserve diagnostics for any failing matrix cases."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=pathlib.Path)
    parser.add_argument("output", type=pathlib.Path, help="new output directory")
    parser.add_argument("--profile", choices=("smoke", "representative", "scaling", "overlap"), default="smoke")
    parser.add_argument("--baseline", action="append", type=pathlib.Path, default=[])
    parser.add_argument("--mode", choices=("timing", "allocations"), action="append")
    parser.add_argument("--variant", choices=VARIANTS, action="append")
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    references = reference_durations(args.baseline)
    args.output.mkdir(parents=True, exist_ok=False)
    matrix = cases(args.profile)
    modes = args.mode or ["timing", "allocations"]
    variants = args.variant or VARIANTS
    manifest = {
        "started_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "profile": args.profile,
        "cases": matrix,
        "modes": modes,
        "variants": variants,
        "binary": str(binary),
        "binary_sha256": sha256(binary),
        "baseline_sha256": {str(path): sha256(path) for path in args.baseline},
        "repository_head": query(["git", "rev-parse", "HEAD"]),
        "platform": platform.platform(),
        "processor": platform.processor(),
        "logical_cpus": os.cpu_count(),
        "rustc": query(["rustc", "-vV"]),
        "cargo": query(["cargo", "-V"]),
        "rustflags": os.getenv("RUSTFLAGS"),
        "cargo_encoded_rustflags": os.getenv("CARGO_ENCODED_RUSTFLAGS"),
        "command": sys.argv,
    }
    (args.output / "provenance.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    failures = 0
    with (args.output / "results.ndjson").open("w", encoding="utf-8", buffering=1) as output, \
            (args.output / "failures.ndjson").open("w", encoding="utf-8", buffering=1) as errors:
        for case in matrix:
            reference = references.get(case[:4], "-")
            for mode in modes:
                for variant in variants:
                    command = [str(binary), mode, variant, *map(str, case), str(reference)]
                    process = subprocess.run(command, capture_output=True, text=True, check=False)
                    if process.returncode == 0:
                        output.write(json.dumps(json.loads(process.stdout)) + "\n")
                    else:
                        failures += 1
                        errors.write(json.dumps({"command": command, "exit": process.returncode,
                                                 "stdout": process.stdout, "stderr": process.stderr}) + "\n")
                        print(f"Failed: {mode} {variant} {case}", file=sys.stderr, flush=True)
    print(f"Wrote {args.output / 'results.ndjson'} with {failures} failed invocations", file=sys.stderr)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
