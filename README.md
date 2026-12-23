# Ironlark

A native Linux x86-64 quadrotor simulator and GPS-denied autonomy stack. It runs [ironlark-webots](https://github.com/siroccoros/ironlark-webots) (ODE physics at 500 Hz), ArduPilot Copter 4.7.1 SITL (EKF3), and one C++20 autonomy binary (`autonomy/ironlark-autonomy`) without Docker, ROS, or Python in the flight loop.

Three processes run during a flight. `webots-bin` steps physics in lockstep with ArduPilot and loads `flight_bridge.wbplugin.so` and `flight_observer.wbplugin.so` in-process over ABI v2. `arducopter` runs EKF3, while `flight_observer` cuts simulated GPS whenever the drone enters an enclosure. `ironlark-autonomy` reads noisy 250 Hz IMU, 10 Hz 32x900 LiDAR, and 50 Hz 640x480 camera frames from a lock-free `/dev/shm` ring, runs 6-DoF LiDAR-inertial odometry, 3D occupancy mapping, A* planning, and cubic B-spline trajectory generation, switches EKF3 to vision estimates on GPS loss, and serves a browser dashboard at `http://127.0.0.1:8080`. Ground truth never enters the autonomy binary; `tools/gate.cpp` checks that boundary statically.

## Setup and usage

Needs Linux x86-64 with OpenGL 3.3+, `clang++` (or `g++`), `lld`, `ninja`, `make`, `git`, `python3`, `libzstd-dev`, and `uv`.

```sh
./ironlark setup                     # sets up ironlark-webots, ArduPilot SITL, .venv, and ./build.sh
./ironlark doctor                    # checks toolchain, SITL, and ironlark-webots
./ironlark run                       # flies the mission world with GCS at http://127.0.0.1:8080
./ironlark run --standby             # holds on the pad waiting for GCS commands
./ironlark check --world mission     # headless mission + ground-truth check (also: warehouse, canyon, compound)
./ironlark check --record            # records a lossless zstd .ilbag stream
./tools/ironlark-gate --fast         # ELF size, firewall, unit tests, fuzzers, and microbenchmarks (~180 ms)
./tools/ironlark-gate --flight --world mission --seed 7
```

Rebuild all 7 native targets after C++ edits with `./build.sh`. Set `WEBOTS_HOME=/path/to/ironlark-webots` if your checkout is not at `../ironlark-webots` or `.cache/ironlark-webots`.

## Controls

In the Webots 3D view, left-drag orbits around the drone and releasing snaps back to follow view. Keys `1` Chase, `2` Tail, `3` Overview, `4` Free (left-drag orbit, right-drag pan, middle-drag zoom).

In the browser GCS (`http://127.0.0.1:8080`): `P` pan, scroll zoom, `G` go-to, `E` drag exploration box, `H` hold, `Esc` cancel.

## Numbers

Measured on a 4-core i5-4670 with a GTX 1060 3 GB and checked against `budgets.json`:

- `./build.sh` (7 targets): ~10 s cold
- Stripped binaries: `ironlark-autonomy` 459 KB (4 shared libraries), `ilbag` 42 KB, `flight_bridge.wbplugin.so` 60 KB, `flight_observer.wbplugin.so` 108 KB
- Hot loops (median): `occ_update` 245 us, `occ_inflate` 713 us, `astar_shortcut` 42 us, `lio_icp` 337 us, `traj_build` 467 us
- Mission flight (`mission`, seed 7): 0 contacts, 0 reversals, 4.9 cm LIO RMSE, ~5 cm landing error, ~2 ms p95 replan, ~41 MB peak PSS, ~77 s airborne
