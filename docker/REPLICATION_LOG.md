---
venue: RAL
year: 2023
repo: SofaDefrost__SoftRobots.DesignOptimization
url: https://github.com/SofaDefrost/SoftRobots.DesignOptimization
commit: 57b0e76
paper: An Open Source Design Optimization Toolbox Evaluated on a Soft Finger
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.py, docker/demo/evaluate_baseline.py, docker/demo/sdo_main.py
base_image: ubuntu:20.04
gpu_required: "no"
data: none (parametric gmsh geometry generated at run time; SOFA v22.12.00 binary release 369 MB downloaded at build)
demo: "SensorFinger, problem 0: gmsh meshing + SOFA FEM of the baseline design (10 mm cable pull), one-at-a-time sensitivity analysis (7 variables x 2 samples), 100-trial optuna NSGA-II design optimization, Pareto front from the sqlite study"
run_command: docker build -t osrr/sofadefrost__softrobots.designoptimization:demo . && docker run --rm --name osrr_sdo --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/sofadefrost__softrobots.designoptimization:demo
result: partial
result_detail: "Baseline finger in SOFA: deformation volume 45.9 uL, bending 20.47 deg (paper Table I: 41.5 uL, 21.1 deg); OAaT sensitivity done; NSGA-II 100 trials (paper 1500) in 11 min on 3 CPUs: 90 feasible, 10 infeasible penalized, 7-design Pareto front, angles 18.0-21.3 deg (paper front reaches 28 deg); RESULT PASS"
fixes: en_US.UTF-8 locale generated (Generation.py calls setlocale); SQLAlchemy pinned < 2 for optuna 2.10; main.py run through docker/demo/sdo_main.py which replaces run_with_timeout (upstream blocks forever on queue.get() when gmsh fails in the child process); headless baseline evaluation helper instead of the GUI-only -sd command
image_size: 2.1 GB
build_minutes: 4
work_minutes: 75
date: "2026-12-16"
---

## Summary
The toolbox is pure Python on top of SOFA. The official SOFA v22.12.00 Linux binary release (the
version the README says was tested) already ships SofaPython3, SoftRobots, SoftRobots.Inverse and
STLIB, and its Python modules are built for CPython 3.8, so the image is Ubuntu 20.04 + that zip
(sha256-checked) + gmsh 4.11.1 / optuna 2.10.0 as pinned in the README. No compilation is needed
and everything runs on CPU. The SensorFinger example works headless: the baseline design gives
45.9 uL deformation volume and 20.47 deg bending (paper Table I: 41.5 uL and 21.1 deg), the
sensitivity analysis runs, and a 100-trial NSGA-II optimization produces a Pareto front.
Marked partial because the paper's optimization used 1500 designs (30 generations) and its Pareto
front / fabricated finger results (Figs. 5, 6, 11, Tables I-III) were not reproduced; only two
generations were run, which explore a much narrower angle range (18-21.3 deg vs up to 28 deg).

## Repository
- `main.py`: CLI (`-o` optimization, `-sa` sensitivity analysis, `-sd` SOFA GUI simulation).
- `Models/BaseConfig.py`: design-variable / objective config + gmsh mesh cache and timeout subprocess.
- `Models/SensorFinger/`: gmsh parametric geometry, SOFA scene with fitness controller, configs
  (problem 0 = 7 variables, objectives PenalizedVolumeSensibility and AbsoluteBendingAngle), mold generation.
- `Applications/`: headless evaluation loop, optimization, sensitivity analysis, GUI simulation.
- `SolverLibraries/optuna`: NSGA-II (population 50) / MOTPE / CMA-ES / TPE.
- Other models (TripodFinger, SensorFinger4Cavities, CabledTrunk) and a gmsh tutorial; not run.

## Steps
1. Read README/main.py/Applications. Found that the SOFA v22.12.00 Linux zip contains SoftRobots,
   SofaPython3 and STLIB (`plugins/*/lib/python3/site-packages`), built for cpython-38: chose
   `ubuntu:20.04` and set `SOFA_ROOT`, `PYTHONPATH`, `LD_LIBRARY_PATH=/opt/sofa/lib` (Qt, GLEW, ICU
   are bundled). Pip pins: numpy 1.23.5, gmsh 4.11.1, optuna 2.10.0, SQLAlchemy 1.4.49, cmaes,
   plotly, matplotlib, pandas. Containers run with `--cpus=3`; there is nothing to compile, so no
   parallel build jobs are involved (MAKEFLAGS not needed).
2. First run of `main.py -n SensorFinger -op 0 -o -ni 1 -np` failed:
   `locale.Error: unsupported locale setting` from `Generation.py`
   (`locale.setlocale(locale.LC_ALL, 'en_US.UTF-8')`). Fixed by installing `locales` and
   `locale-gen en_US.UTF-8`. Then one trial ran in ~5 s (meshing + 2 SOFA runs of 80 steps).
3. Paper numbers (arXiv 2304.07260): time step 0.01 s, E = 3 MPa, nu = 0.3, ~500-node mesh,
   ~2 s per design, NSGA-II population 50, 1500 designs; Table I baseline 41.5 uL / 21.1 deg.
   Wrote `docker/demo/evaluate_baseline.py` (headless baseline evaluation with extra
   VolumeSensibility/InitialVolume objectives in the same 80-step simulation) and
   `docker/demo/run_demo.py` (copies the toolbox to a temp dir or `DEMO_OUTPUT_DIR`, runs baseline,
   sensitivity analysis, optimization, reads the optuna study, prints checks and RESULT).
4. First full demo hung in the sensitivity analysis at 0% CPU (main process in `pipe_read`).
   Cause: `GmshDesignOptimization.run_with_timeout` joins the gmsh child process and then calls
   `result_queue.get()` without a timeout; when gmsh raises in the child (JointHeight = 5.0, the
   lower bound), the child exits without a result and the parent blocks forever. This is likely the
   "optimization loop stalled" Known Issue of the README. Fix without touching tracked files:
   `docker/demo/sdo_main.py` replaces the method (get with timeout, raise on failure) and runs
   `main.py` via `runpy`. The sensitivity analysis then retries 5.3, 5.6, 5.9, 6.2 as designed, and
   infeasible optimization trials are penalized with -inf as designed.
5. Short run (4 trials) PASS in 3 min; final default run (100 trials) PASS in 13 min 21 s.

SOFA also prints `TetrahedronSetTopologyContainer ... Cannot find edge` errors at scene init for
every design (gmsh mesh edge list inconsistent with triangles); they are non-fatal and the
objectives are computed.

## Result
```
[demo] baseline design: deformation volume = 45.9 mm^3 (uL), initial cavity volume = 809.0 mm^3, penalized volume metric = 854.8, absolute bending angle = 20.47 deg
[demo]   (paper Table I, finger baseline in SOFA: 41.5 uL, 21.1 deg)
Sensitivity analysis done with method OAaT:
Objective PenalizedVolumeSensibility:
JointSlopeAngle: -0.03  OuterRadius: 86.87  JointHeight: -1.00  CavityCorkThickness: -39.95
BellowHeight: 22.26  WallThickness: -40.70  PlateauHeight: 15.22
Objective AbsoluteBendingAngle:
JointSlopeAngle: -59.24  OuterRadius: -19.98  JointHeight: 29.50  CavityCorkThickness: 31.18
BellowHeight: 17.03  WallThickness: 55.03  PlateauHeight: -21.70
[demo] $ /usr/bin/python3 /opt/sdo/docker/demo/sdo_main.py -n SensorFinger -op 0 -o -ni 100 -np
[demo] trials: 100 complete, 90 with finite objectives, 10 infeasible geometries penalized
[demo] Pareto front (7 designs): trial | PenalizedVolumeSensibility | bending angle [deg]
[demo]   # 38 |    1831.5 |  19.97
[demo]   # 66 |    1325.6 |  20.03
[demo]   # 97 |    1265.2 |  20.43
[demo]   # 76 |    1149.2 |  20.68
[demo]   # 77 |    1015.1 |  20.78
[demo]   # 83 |     974.2 |  20.88
[demo]   # 49 |     788.1 |  21.27
[demo] bending angle over trials: min 18.02, max 21.27 deg
[demo] check baseline simulated       ok
[demo] check sensitivity analysis     ok
[demo] check optimization ran         ok
[demo] check trials stored            ok
[demo] check feasible designs found   ok
[demo] check pareto front non-empty   ok
[demo] RESULT: PASS
real	13m20.999s
```
(Sensitivity values rounded here; sensitivities are percentages of the global objective range.)

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/SofaDefrost__SoftRobots.DesignOptimization.git
cd SofaDefrost__SoftRobots.DesignOptimization
docker build -t osrr/sofadefrost__softrobots.designoptimization:demo .
docker run --rm --name osrr_sdo --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
  osrr/sofadefrost__softrobots.designoptimization:demo
# keep meshes, logs and the optuna DB:
mkdir -p <out> && chmod 777 <out>
docker run --rm --name osrr_sdo --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
  -e DEMO_OUTPUT_DIR=/out -v <out>:/out osrr/sofadefrost__softrobots.designoptimization:demo
# paper-scale run (1500 designs, ~3 h on 3 CPUs, not run): -e DEMO_N_ITER=1500 -e DEMO_SA=0 -e DEMO_TIMEOUT=18000
```
`--cpus=3` and `NVIDIA_VISIBLE_DEVICES=void` are only needed on a shared host with an NVIDIA
default runtime; both are harmless elsewhere.

## Limitations / notes
- Only 100 NSGA-II trials (2 generations) instead of the paper's 1500, so the Pareto front is
  narrow and not comparable with Figs. 5/6/11; NSGA-II is unseeded in the toolbox, so trial values
  vary between runs (the baseline evaluation is deterministic).
- Problem 0 optimizes PenalizedVolumeSensibility = |volume growth - initial volume|, not the raw
  deformation volume of Table I; the baseline helper reports both.
- The paper's sensitivity plot (Fig. 12) is around the "large finger" design; the demo runs the
  toolbox's OAaT around the baseline, so values differ. Wall thickness and outer radius are still
  among the most influential for the volume objective. The "Undoable geometries" list printed by
  the toolbox lists every variable (k != 0.1 is always true); only JointSlopeAngle (upper bound)
  and JointHeight = 5.0 actually failed and were replaced.
- `evaluate_fitness` runs the same simulation once per jointly assessed objective (2 identical
  SOFA runs per trial), doubling the time; left unchanged.
- SOFA GUI commands (`-sd`, `-so fo/be`) and mold generation were not run (need a display and
  interactive input). The other models (TripodFinger etc.) were not tried.
- Experimental validation (fabricated fingers, air-flow sensor) is hardware and not replicable.

## Reviewer note (main session, 2026-12-16)
Partial confirmed. The baseline finger in SOFA is close to the paper's Table I: 45.9 uL against 41.5 uL, and 20.47 deg against 21.1 deg. The optimization ran with only 100 NSGA-II trials, unseeded, against the paper's 1500, so its Pareto front (bending angle up to 21.3 deg) cannot be compared with the paper's, which reaches 28 deg. The sensitivity analysis ran around the baseline design, not the paper's "large finger" design. The upstream run_with_timeout hang (queue.get() with no timeout when gmsh fails in the child process) is worked around by a wrapper in our own files.
