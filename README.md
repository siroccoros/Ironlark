# Ironlark

Native Linux x86-64 quadrotor simulation and GPS-denied autonomy stack. Runs [ironlark-webots](https://github.com/siroccoros/ironlark-webots) (ODE at 500 Hz), native ArduPilot Copter 4.7.1 SITL (EKF3), and a single C++20 autonomy binary (`autonomy/ironlark-autonomy`) with no Docker, no ROS, and no Python in the flight loop.

## What runs during a flight

Three processes communicate on the host:

1. **`webots-bin`** ([siroccoros/ironlark-webots](https://github.com/siroccoros/ironlark-webots)) steps ODE physics at 2 ms (500 Hz) in lockstep with ArduPilot and loads `flight_bridge.wbplugin.so` and `flight_observer.wbplugin.so` in-process via ABI v2 (`dlopen`, zero IPC pipes).
2. **`arducopter`** runs Copter 4.7.1 SITL with EKF3 (`config/flight.parm`, `config/external_nav.parm`). `flight_observer` toggles `SIM_GPS1_ENABLE=0` and `SIM_GPS1_NUMSATS=0` over MAVLink `serial1` (TCP 5762) when the aircraft enters an indoor enclosure; autonomy only sees `serial0` (TCP 5760).
3. **`ironlark-autonomy`** reads noisy 250 Hz IMU, 10 Hz 32x900 LiDAR, and 50 Hz 640x480 BGRA camera frames directly from a lock-free POSIX shared-memory ring (`/dev/shm/ironlark-*`, `sensing/shm_bus.hpp`). Ground truth never enters this binary; `tools/gate.cpp` statically enforces the boundary across all autonomy sources.

Inside `ironlark-autonomy` (512 KB stripped ELF, 4 shared libraries: `libm`, `libc`, `libstdc++`, `libgcc_s`):

- **Odometry & mapping (`autonomy/lio_map.hpp`, `autonomy/math_kernels.hpp`)**: 6-DoF gyro-propagated LiDAR scan matcher (static gyro bias calibration, stationary accelerometer tilt alignment, rolling-submap hybrid point-to-plane / point-to-point Gauss-Newton ICP; never reads Webots' noiseless orientation), 3D log-odds voxel grid (`84 x 84 x 7 m`, `0.5 m` cells), bit-exact C-space obstacle dilation and EDT, 3D frontier scoring, and 18-connected A* with line-of-sight shortcutting.
- **Trajectory (`autonomy/trajectory.hpp`)**: C2 cubic B-spline with corner rounding against the inflated map and jerk-limited speed profile (up to 3.0 m/s outdoors, 2.6 m/s indoors). Replans stitch from the committed trajectory state.
- **Control & GCS (`autonomy/mavlink_pilot.hpp`, `autonomy/gcs_server.hpp`, `autonomy/autonomy_main.cpp`)**: streams `VISION_POSITION_ESTIMATE` to EKF3 (`EK3_SRC2_* = 6`), freezes the GPS-to-odometry offset on GPS loss, switches EKF source sets live, and serves the browser GCS (`autonomy/gcs.html`) on `http://127.0.0.1:8080`.
- **Recording (`tools/ilbag.cpp`)**: standalone 44 KB binary recording/replaying zstd-compressed sensor streams directly from the shared-memory bus.

## Build and run

Requirements: Linux x86-64, OpenGL 3.3+, `clang++` (or `g++`), `lld`, `ninja`, `make`, `git`, `python3`, `libzstd-dev`, `uv`.

```sh
./ironlark setup                     # clones & builds ironlark-webots (unless WEBOTS_HOME or ../ironlark-webots exists), builds ArduPilot SITL, creates .venv, runs ./build.sh
./ironlark doctor                    # verify toolchain, SITL, and ironlark-webots
./ironlark run                       # launch mission world (60 Hz viewport, 50 Hz drone POV) + GCS at http://127.0.0.1:8080
./ironlark run --standby             # hold on the pad and accept commands from the GCS
./ironlark check --world mission     # headless outdoor-to-interior mission + ground-truth judge (also: warehouse, canyon, compound)
./ironlark check --record            # record lossless zstd .ilbag stream
./ironlark gate                      # run C++20 binary-size, firewall, unit, fuzzer, and microbenchmark gate (~150 ms)
./ironlark gate --flight --world mission --seed 7   # full end-to-end flight regression gate
```

To rebuild all 7 native C++20 targets after editing code (no build system, single bash script):

```sh
./build.sh
```

Set `WEBOTS_HOME=/path/to/ironlark-webots` if your [ironlark-webots](https://github.com/siroccoros/ironlark-webots) checkout is not at `../ironlark-webots` or `.cache/ironlark-webots`.

## Controls

In the Webots 3D viewport: left-drag to orbit around the moving drone (release to return to follow view). Keys `1` Chase, `2` Tail, `3` Overview, `4` Free (left-drag orbit, right-drag pan, middle-drag zoom).

In the browser GCS (`http://127.0.0.1:8080`): `P` pan, scroll zoom, `G` Go-To, `E` drag exploration box, `H` hold, `Esc` cancel.

## Measured baselines (`budgets.json`)

Checked automatically on every `./ironlark gate` and CI run (4-core Intel i5-4670, GTX 1060 3 GB):

- **Compile (`./build.sh`, 7 targets)**: ~17 s cold
- **Binary sizes (stripped ELF)**: `ironlark-autonomy` 512 KB, `ilbag` 44 KB, `flight_bridge.wbplugin.so` 68 KB, `flight_observer.wbplugin.so` 115 KB
- **Autonomy hot loops (median)**: `occ_update` 266 us, `occ_inflate` 736 us, `astar_shortcut` 40 us, `lio_icp` 483 us, `traj_build` 497 us
- **Mission flight (`mission`, seed 7)**: 0 contacts, 0 reversals, 4.4 cm LIO RMSE, 5.1 cm landing error, 1.9 ms p95 replan time, 88.2 s airborne

## Layout

- `ironlark` — CLI entry point (`setup`, `doctor`, `run`, `check`, `gate`, `replay`, `check-recording`, `check-replay`)
- `build.sh` — single-command parallel C++20 build for all native binaries and plugins
- `budgets.json` — zero-slack ELF size, microbenchmark, and flight metric budgets enforced by `tools/gate.cpp`
- `autonomy/` — C++20 autonomy stack (`autonomy_main.cpp`, `lio_map.hpp`, `math_kernels.hpp`, `trajectory.hpp`, `mavlink_pilot.hpp`, `shm_sub.hpp`, `gcs_server.hpp`, `gcs.html`, `json_mini.hpp`)
- `controllers/` — in-process Webots ABI v2 plugins (`flight_bridge`, `flight_observer`)
- `sensing/` — lock-free POSIX shared-memory bus (`shm_bus.hpp`), frame math (`frames.py`), and MAVLink parser (`mavlink_mini.py`)
- `worlds/` — procedural Webots world generators (`mission`, `warehouse`, `canyon`, `compound`, `forest`)
- `config/` — `sensors.json`, `flight.parm`, `external_nav.parm`, `ardupilot-webots-clock.patch`
- `tools/` — `gate.cpp`, `ilbag.cpp`, `build_sitl.py`, `check_recording.py`, `check_replay.py`
- `tests/` — `mission_eval.py`, `motion_quality.py`, `flight_smoke.py`, `test_checks.py`
