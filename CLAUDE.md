# CLAUDE.md

## What this is

FOCI (Gomez Andreu, Martínez, Wilder-Smith, Klemm, Patil, Tordesillas, Hutter, "FOCI: Trajectory Optimization on
Gaussian Splats", IROS 2025; extended journal version arXiv 2611.33380): orientation-aware trajectory optimisation
where both the robot and the environment are sets of 3D Gaussians. The collision cost is the Gaussian overlap
integral summed over all (robot sample, environment Gaussian) pairs, evaluated with a custom CasADi callback whose
forward pass and Jacobian run as NVIDIA Warp kernels (CUDA, or Warp's CPU backend). Trajectories are uniform cubic
B-splines; velocity/acceleration limits use MINVO hulls; the NLP is solved with IPOPT (the paper used HSL MA27).
Initial guess from OMPL RRT* on a voxel occupancy grid (or straight line / uniform). Pure Python.

## Layout

- `src/robots/` - `MobileRobot` (x, y, yaw; ANYmal-like), `DroneRobot` / `StandardDroneRobot` (yaw, tilt from
  acceleration), `ManipulatorRobot` (URDF via urdf2casadi, Gaussians per link).
- `src/environment/` - `GaussianEnvironment` (static), `GaussianEnvironmentOnline` (moving obstacles),
  `convolution.py` (Warp kernels + CasADi callbacks: static/online forward and Jacobian).
- `src/optimization/` - `problem.py` (static NLP), `problem_online.py` (time-varying), `solver.py` (IPOPT options),
  `utils.py` (costs, constraints).
- `src/planning/` - `Planner` (static; caches the built NLP across `plan()` calls), `OnlinePlanner`, `JointGroups`,
  `PlanningResult`.
- `src/initialize/` - `RRTStarInitializer` (OMPL), `StraightLineInitializer`, `UniformControlPointsInitializer`.
- `src/benchmark/` - Bonsai / Coffee Table / Forest benchmarks vs own CHOMP and STOMP implementations, metric
  helpers (`utils.py`: `median_solve_time`, `scene_size`, `task_path_length`, `minimum_robot_environment_distance`).
- `src/visualization/` - viser-based visualiser (web server, port 8080).
- `demos/` - `stonehenge.py`, `bonsai.py`, `coffe_table.py`, `forest.py`, `barrel_rock_epitrochoid.py` (all open viser).
- `data/stonehenge.ply` - Git LFS (34 MB, 138,829 Gaussians); the Polycam scenes (Barrel, Rock, Bonsai, Coffee Table,
  Forest) are not distributed. `docs/results.csv` - authors' benchmark results for the Polycam scenes.
- `tests/test_standard_drone.py` - pytest for the drone tilt model. `urdf2casadi/` is an empty gitlink.

## Build / run (upstream)

```bash
pip install -r requirements.txt          # Python 3.10; ships CasADi 3.7.2 with IPOPT+MUMPS
# MA27: licensed HSL sources in ./coinhsl (upstream Dockerfile builds HSL, IPOPT, CasADi from source)
git lfs pull                             # data/stonehenge.ply
python3 -m demos.stonehenge              # opens viser at http://localhost:8080
```

## Docker (replication)

- Upstream `Dockerfile` (nvidia/cuda 12.2 Ubuntu 20.04) needs `COPY coinhsl` (licensed HSL MA27): not buildable
  without a licence; left untouched.
- `docker/Dockerfile.demo` (`python:3.10-slim-bookworm`): pinned `requirements.txt` (minus the editable
  urdf2casadi line, installed from the same commit), Stonehenge splat fetched from GitHub LFS media and sha256-checked
  into `/opt/foci_data`, non-root user `foci`. IPOPT uses MUMPS instead of MA27.
- `docker/demo/stonehenge_benchmark.py` (default CMD): the 6 Stonehenge crossings of `demos/stonehenge.py`, headless;
  warm-up + median of 3 per query; success, time, normalised path length, clearance; prints
  `[demo] RESULT: PASS|FAIL`. Env: `FOCI_DEVICE` (cuda|cpu), `FOCI_ROBOT` (1g|3g), `FOCI_XY_LIMITS` (0|1), `FOCI_REPEATS`,
  `FOCI_LINEAR_SOLVER`, `FOCI_OUT_DIR`.

```bash
docker build -f docker/Dockerfile.demo -t osrr/leggedrobotics__foci:demo .
docker run --rm --gpus all --cpus=3 osrr/leggedrobotics__foci:demo
docker run --rm --gpus all --cpus=3 -e FOCI_ROBOT=3g osrr/leggedrobotics__foci:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e FOCI_DEVICE=cpu -e FOCI_REPEATS=1 osrr/leggedrobotics__foci:demo
```
