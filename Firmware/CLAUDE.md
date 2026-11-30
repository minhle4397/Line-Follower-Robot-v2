# Firmware — Line Follower Robot v2

C11 firmware for a 5-sensor IR line follower. Currently only hardware-independent logic exists (no HAL/drivers/main yet); everything builds and runs on the host.

## Layout

- `App/app_config.h` — tuning: control period (5 ms / 200 Hz), steering PID gains, base speed. Duty range is ±1000.
- `Ecual/line_algo.[ch]` — sensor calibration (min/max per channel), normalization to 0..1000, weighted-average position −2000..+2000 (`LineAlgo_Position` returns false when the line is lost and leaves `*pos` untouched).
- `Services/pid.[ch]` — PID with integral clamp (`i_max` limits `integ`, not `ki*integ`), output clamp, and no derivative kick on the first update after `Pid_Reset`.
- `sim/sim.c` — software-in-the-loop sim (kinematic car + fake ADC); 4 scenarios, pass if final error < 2 mm. `--csv` dumps a trace.
- `tests/` — Unity tests + the CMake project for everything host-side.
- `tools/plot_csv.py` — plot a CSV trace: `python3 tools/plot_csv.py sim.csv t y_mm pos`.

## Build & test

```sh
cmake -S tests -B build
cmake --build build
ctest --test-dir build        # unit_tests + sim_converges
./build/sim --csv > sim.csv
```

Warnings are errors (`-Wall -Wextra -Wshadow -Wdouble-promotion -Werror`); keep it clean.

## Conventions

- API naming: `Module_Function` (e.g. `LineAlgo_CalUpdate`, `Pid_Update`); types end in `_t`.
- Fixed-width integer types; integer math in sensor processing, float only in PID/sim.
- Loop indices `uint32_t`, unsigned literals with `U`, braces on every `if`/loop.
- Format with `clang-format -i` (config in `.clang-format`, 4 spaces, 100 cols, includes not sorted).
- Every logic change needs a Unity test; after changing gains in `app_config.h`, run the sim.
