# CLAUDE.md

## What this is

HyperSLAM (Hug, Bänninger, Alzugaray, Chli, "Continuous-Time Stereo-Inertial Odometry", RA-L 7(3), 2022): sliding-window
visual odometry whose trajectory is a cumulative cubic B-spline on SE(3), optimized with Ceres. C++20, ROS 1 Noetic.
Development is discontinued. The original 2022 code of the paper is attached to upstream issue #11.

**What the release covers:** the stereo mode runs. The stereo-inertial mode does not: `CeresOptimizer::updateSensor(IMU&)`
in `internal/hyper/optimizers/ceres/optimizer.cpp` is `CHECK(false)`, so the first IMU message aborts the program.

## Layout

- `apps/hyperslam/main.cpp` - executable: `HyperSLAM <settings.yaml> <output dir>`. SIGUSR1 waits for the backend,
  writes `estimation.hyper` (100 Hz) and exits. `apps/tests` - gtest gradient checks. `apps/benchmarks` is empty.
- `internal/hyper/system/` - ROS wiring: module (subscribers), frontends (`visual/klt.cpp`, `inertial/direct.cpp`), backend
  thread with an unbounded queue.
- `internal/hyper/optimizers/` - `abstract.cpp` (window, spline extension, triangulation), `ceres/optimizer.cpp`
  (residuals, solver), `evaluators/` (bearing, pixel, inertial, manifold residuals with analytic Jacobians).
- `resources/datasets/{euroc,kitti}` - settings and ground truth. `evaluation/run.py`, `run.sh` - runs plus evo metrics.
- Fetched by CMake at pinned commits: HyperSensors, which fetches HyperState, which fetches HyperVariables.

## Build (upstream)

`cmake -S . -B build && cmake --build build` (binaries in `bin/`). Needs GCC 10, CMake >= 3.19 (sources on INTERFACE
libraries), Ceres >= 2.1 (`ceres::Manifold`) built with the same `-march=native`, glog from source.

## Docker (replication)

- `Dockerfile` (`ros:noetic-perception-focal`, CPU only). No upstream file is changed. Usage is in its header.
- `docker/run_demo.py` (default command): unit tests, then `evaluation/run.sh` per sequence in `SEQS` with `SETUP`, with only
  `show_tracks` switched off, and ATE RMSE from evo against Table I (pass: <= 1.5 x paper and >= 95 % coverage).
- `docker/Dockerfile.original`, `docker/run_original.py`: build the original 2022 code (downloaded, sha256 checked) and run
  EuRoC stereo and stereo-inertial against Table I (`SETUPS`, `SEQS`, `RATE`).
- `docker/asl_to_bag.py`: EuRoC sequence in ASL format to a rosbag.
