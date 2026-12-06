# CLAUDE.md

## What this is
Newton-PnP (Jubran, Fares, Alfassi, Ayoub, Feldman; IROS 2022): a provably (globally) optimal PnP solver.
The PnP cost (sum of squared object-space distances of 3D points to the back-projected rays) is written as a
quaternion polynomial; its SOS/SDP dual relaxation is solved with a barrier (interior point) method whose inner
steps are Newton iterations, followed by a local search. Intended for on-board pose estimation on a
Raspberry Pi Zero attached to a DJI Tello toy drone (ArUco markers with known 3D positions).

## Build
Requires a C++17 compiler, OpenCV (tested upstream with 3.4.16; works with 4.5.4), Eigen >= 3.3, Boost headers.
```
mkdir build && cd build && cmake -DCMAKE_CXX_FLAGS="-include optional" .. && make -j3
./NPnP
```
(`-include optional` is needed with GCC >= 11: `src/PnP/DualVar.h` uses `std::optional` without including `<optional>`.)

## Architecture
- `src/main.cpp` - example: 7 hard-coded 2D/3D pairs (not a consistent pose), prints R and t.
- `src/NewtonPnP/NewtonPnP.{h,cpp}` - public API: `NewtonPnP(K, dist)`, `newton_pnp(img_pts, obj_pts, FramePose&)`.
  Converts pixels to unit rays with K^-1 (in float32), calls the solver; result is world->camera (x_c = R X + t).
- `src/PnP/` - solver core: `PnpObjective` (builds 9x9 M matrix from points/lines/weights), `PnpProblemSolver`
  (+ `PnpBarrierMethodSolver.cpp`: barrier method, Newton centering steps, line search), `DualVar`,
  `PnpLocalSearch`, `QuaternionVector`, `PnpResult` (quaternion -> R, t).
- `src/RansacOptimalPnP/` - RANSAC wrapper (compiled, unused by the example). `src/PnP/PnPRansac.cpp` is not compiled.
- `src/FramePose/FramePose.h` - pose container (Eigen + cv::Mat).

## Docker (replication)
- `Dockerfile` (ubuntu:22.04, apt OpenCV 4.5.4/Eigen 3.4/Boost) builds the upstream `NPnP` and `docker/npnp_bench`.
- `docker/bench.cpp` + `docker/CMakeLists.txt` - synthetic benchmark: random poses, 12 points, Gaussian pixel noise
  std 0..10 px, 100 trials/level; compares Newton-PnP with OpenCV solvePnP ITERATIVE, EPNP, EPNP+LM, SQPNP
  (rotation error, translation error, reprojection RMSE, runtime). PASS if exact at zero noise and median rotation
  error at 10 px is within 1.5x of SQPnP and EPnP.
- `docker/run_demo.sh` - default CMD; env TRIALS, NPTS, SEED.
```
docker build --progress=plain -t osrr/rbdlabhaifa__newton-pnp:demo .
docker run --rm --name osrr_npnp osrr/rbdlabhaifa__newton-pnp:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/rbdlabhaifa__newton-pnp:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/rbdlabhaifa__newton-pnp:demo osrr/rbdlabhaifa__newton-pnp:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
