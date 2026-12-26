# CLI

The CLI loads a G-code file, selects the standard dialect, configures axes and
limits, and runs the production CNC with a virtual bus.

```bash
printf "G90 G01 X1 F600\nG91 G01 Y-0.5\n" > demo.nc
cargo run -p boundless-cli -- simulate demo.nc --axes X,Y,Z --cycle-ms 1 --timeout-ms 60000 --out output/trace.csv
cargo run -p boundless-cli -- simulate --help
```

Axes default to X,Y,Z, start at zero and use millimeters. The logical cycle
may be 1–50 ms. The timeout is wall time from program start. CSV output is
optional. Existing files require `--overwrite`. The trace includes setup and
idle exchanges. See [trace format](trace-format.md) and [simulation](simulation.md).

The scheduler uses real threads. Wall-clock timing and the number of idle exchanges can vary. The configured limits are 100 mm/s, 1000 mm/s² and 10000 mm/s³. Compilation failures, timeouts, motion faults and trace overflow return a nonzero exit status.
