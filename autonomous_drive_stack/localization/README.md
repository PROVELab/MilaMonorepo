# Localization

Works out where the car is by fusing the IMU with GPS/RTK, wheel speed (inverter
rpm) and steering angle in an error-state Kalman filter.

## Files

```
localization/
├── CMakeLists.txt
├── include/loc/          what each part offers (C++ headers)
│   ├── config.hpp
│   ├── eskf.hpp
│   ├── localizer.hpp
│   └── live_localizer.hpp
├── src/                  how each part works (matching .cpp files)
│   ├── eskf.cpp
│   ├── localizer.cpp
│   └── live_localizer.cpp
├── tests/
│   └── test_localizer.cpp
└── tools/
    ├── replay.cpp
    ├── sim_drive.py
    ├── evaluate.py
    ├── rosbag_to_replay.py
    └── evaluate_bag.py
```

In C++ a header (`.hpp`) declares what exists: classes, functions, settings.
The `.cpp` file with the same name implements it. Other code only includes the
headers, e.g. `#include "loc/localizer.hpp"`.

| File | What it is |
|---|---|
| `CMakeLists.txt` | Builds the filter libraries, replay programs, and GoogleTest tests. The integration branch can build this directory standalone; see the build instructions below. |
| `config.hpp` | Every setting in one place. At the top, on/off switches for each sensor (`LOC_USE_*`) and number precision (`LOC_SCALAR`). Below, noise levels, where things are mounted on the car, vehicle size and fault limits. Values marked PLACEHOLDER must be measured on the car. |
| `eskf.hpp`, `eskf.cpp` | The Kalman filter maths, nothing car-specific: move the estimate forward with each IMU sample, correct it with a measurement (skipping outliers), and fold the correction in. |
| `localizer.hpp`, `localizer.cpp` | The car-specific layer: what each sensor should read, start-up (level the IMU, then find the heading), faults that should stop the car, and the output (position, lat/lon/alt, the error it believes it has). Needs readings in time order. |
| `live_localizer.hpp`, `live_localizer.cpp` | What the car calls. On the car, readings arrive late and out of order (GPS ~50-100 ms late), so this holds them for 0.15 s, passes them to the localizer in time order, and predicts the output forward to "now". |
| `test_localizer.cpp` | GoogleTest cases for the filter and live buffer, including IMU gaps, late readings, sensor faults, and initialization. See the standalone build instructions below for the test command. |`autonomous_drive_stack/`: `ctest --test-dir build/localization --output-on-failure` |
| `replay.cpp` | Runs logged sensor data (CSV files) through the filter and writes its estimates (`_est.csv`) and every innovation (`_innov.csv`). Built three ways: `replay` (the car's settings), `replay_f32` (float, like the ESP32) and `replay_all` (every sensor compiled in, for comparisons). |
| `sim_drive.py` | Makes a fake 150 s drive with exact ground truth and every sensor. `--stress` adds GPS outages and bad fixes; `--realistic` adds errors the filter doesn't model (timing, mounting, tyre slip). |
| `evaluate.py` | Runs `sim_drive.py` and `replay` for each sensor combination and compares against the truth. Writes tables and plots to `results/`. Run from this folder after building: `python3 tools/evaluate.py` |
| `rosbag_to_replay.py` | Converts an Isaac Sim recording (`.db3`) into replay CSVs, adding synthetic GPS because the sim has none yet. |
| `evaluate_bag.py` | Scores an Isaac Sim recording in one command: `python3 -I tools/evaluate_bag.py BAG.db3 --name NAME` |

## Standalone build in the integration environment

The integration worktree was tested on Linux with a Pixi environment containing
CMake, a C++23 compiler, Eigen, GeographicLib C++, manif, and GoogleTest.

From the machine's `~/mila-ros-integration` Pixi workspace:

```bash
pixi run cmake \
  -S "$HOME/MilaLocalizationIntegration/autonomous_drive_stack/localization" \
  -B "$HOME/mila-ros-integration/localization-build" \
  -G Ninja \
  -DCMAKE_BUILD_TYPE=Release

pixi run cmake --build \
  "$HOME/mila-ros-integration/localization-build" --parallel 2

pixi run ctest \
  --test-dir "$HOME/mila-ros-integration/localization-build" \
  --output-on-failure
```

The simulation workspace also contains `localization_imu_probe`, a ROS 2
diagnostic package:

- `imu_probe` feeds `/imu_noisy` into the filter to check IMU alignment.
- `synthetic_gps_probe` additionally derives ideal GPS positions from
  `/ground_truth/pose` for simulation-only integration testing.

The synthetic probe assumes Isaac world X/Y/Z correspond to east/north/up and
uses the configured antenna offset. Its GPS is derived from ground truth, so it
does not provide an independent accuracy measurement. The probes do not publish
a localization result or control the vehicle. Their diagnostic freshness
thresholds are not vehicle safety requirements.
## Isaac Sim recording (2026-11-14)

![Isaac Sim error: IMU only vs GPS only vs fused](results/mila_20261114_error.png)

Horizontal error over an 18 s, 25 m drive in Isaac Sim. The recording has no GPS,
so GPS was made from the sim's ground truth plus RTK-like noise: this is a
best case. IMU + GPS: 1.6 cm RMS with GPS at 8 Hz, 3.8 cm at 1 Hz. IMU alone
drifts to tens of metres, and GPS alone is only right at the moment of each fix.
Made with `tools/evaluate_bag.py`.
