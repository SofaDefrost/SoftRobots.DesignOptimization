"""Headless demo of the SoftRobots.DesignOptimization toolbox (SensorFinger example).

Steps (all on CPU, no GUI):
  1. Baseline: gmsh generates the parametric SensorFinger mesh and SOFA simulates a 10 mm cable
     pull (80 steps); prints deformation volume and bending angle of the baseline design.
  2. Optional one-at-a-time sensitivity analysis (main.py -sa -nsa 2 -np), DEMO_SA=1.
  3. Design optimization with optuna NSGA-II (main.py -o -ni DEMO_N_ITER -np).
  4. Reads the optuna sqlite study, prints the Pareto front and checks the results.
Prints "[demo] RESULT: PASS" (exit 0) or "[demo] RESULT: FAIL" (exit 1).

Environment: DEMO_MODEL (SensorFinger), DEMO_OP (0), DEMO_N_ITER (100), DEMO_SA (1),
DEMO_TIMEOUT (3600 s per step), DEMO_OUTPUT_DIR (default: a new temporary directory).
"""
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

TOOLBOX_SRC = os.environ.get("SDO_ROOT", "/opt/sdo")
HERE = os.path.dirname(os.path.abspath(__file__))
# main.py is run through sdo_main.py, which fixes a hang when gmsh fails (see that file).
MAIN = [sys.executable, os.path.join(HERE, "sdo_main.py")]


def log(msg):
    print("[demo] " + msg, flush=True)


def run(cmd, cwd, timeout, log_file):
    log("$ " + " ".join(cmd) + "   (full output: " + log_file + ")")
    proc = subprocess.run(cmd, cwd=cwd, timeout=timeout, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, universal_newlines=True, check=False)
    with open(log_file, "w") as handle:
        handle.write(proc.stdout)
    return proc.returncode, proc.stdout


def main():
    model = os.environ.get("DEMO_MODEL", "SensorFinger")
    op = os.environ.get("DEMO_OP", "0")
    n_iter = int(os.environ.get("DEMO_N_ITER", "100"))
    do_sa = os.environ.get("DEMO_SA", "1") == "1"
    timeout = int(os.environ.get("DEMO_TIMEOUT", "3600"))
    out_root = os.environ.get("DEMO_OUTPUT_DIR") or tempfile.mkdtemp(prefix="sdo_demo_")
    os.makedirs(out_root, exist_ok=True)

    # The toolbox writes meshes and results inside its own tree: work on a copy.
    work = os.path.join(out_root, "toolbox")
    if os.path.exists(work):
        shutil.rmtree(work)
    shutil.copytree(TOOLBOX_SRC, work, ignore=shutil.ignore_patterns(".git", "__pycache__"))
    log("working copy: " + work)
    checks = {}

    # 1. Baseline design
    if model == "SensorFinger":
        helper = os.path.join(HERE, "evaluate_baseline.py")
        code, out = run([sys.executable, helper, work, op], work, timeout,
                        os.path.join(out_root, "baseline.log"))
        baseline = None
        for line in out.splitlines():
            if line.startswith("[baseline] "):
                baseline = json.loads(line[len("[baseline] "):])
        if baseline is None:
            print(out[-4000:])
        else:
            log("baseline design: deformation volume = %.1f mm^3 (uL), initial cavity volume = "
                "%.1f mm^3, penalized volume metric = %.1f, absolute bending angle = %.2f deg"
                % (baseline["VolumeSensibility"], baseline["InitialVolume"],
                   baseline["PenalizedVolumeSensibility"], baseline["AbsoluteBendingAngle_deg"]))
            log("  (paper Table I, finger baseline in SOFA: 41.5 uL, 21.1 deg)")
        checks["baseline simulated"] = code == 0 and baseline is not None

    # 2. Sensitivity analysis (one-at-a-time, 2 samples per variable)
    if do_sa:
        code, out = run(MAIN + ["-n", model, "-op", op, "-sa", "-nsa", "2", "-np"], work,
                        timeout, os.path.join(out_root, "sensitivity.log"))
        start = out.find("Sensitivity analysis done")
        if start >= 0:
            end = out.find("Please consider changing", start)
            print(out[start:end if end > 0 else None].strip(), flush=True)
        else:
            print(out[-4000:])
        checks["sensitivity analysis"] = code == 0 and start >= 0

    # 3. Design optimization
    code, out = run(MAIN + ["-n", model, "-op", op, "-o", "-ni", str(n_iter), "-np"], work,
                    timeout, os.path.join(out_root, "optimization.log"))
    n_err = out.count("[ERROR] >> The geometry is not properly generated")
    for line in out.splitlines():
        if line.startswith("Best Objectives"):
            log(line)
    if code != 0:
        print(out[-4000:])
    checks["optimization ran"] = code == 0

    # 4. Inspect the optuna study
    import optuna  # pylint: disable=import-outside-toplevel
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    study_name = "%s_%s_optuna_evolutionary" % (model, op)
    db = os.path.join(work, "Applications", "OptimizationResults", model, study_name + ".db")
    complete, finite, front = [], [], []
    if os.path.exists(db):
        study = optuna.load_study(study_name=study_name, storage="sqlite:///" + db)
        complete = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
        finite = [t for t in complete if all(math.isfinite(v) for v in t.values)]
        front = sorted(study.best_trials, key=lambda t: t.values[1])
    log("trials: %d complete, %d with finite objectives, %d infeasible geometries penalized"
        % (len(complete), len(finite), n_err))
    log("Pareto front (%d designs): trial | PenalizedVolumeSensibility | bending angle [deg]"
        % len(front))
    for t in front:
        if all(math.isfinite(v) for v in t.values):
            log("  #%3d | %9.1f | %6.2f" % (t.number, t.values[0], math.degrees(t.values[1])))
    if finite:
        angles = [math.degrees(t.values[1]) for t in finite]
        log("bending angle over trials: min %.2f, max %.2f deg" % (min(angles), max(angles)))
    checks["trials stored"] = len(complete) == n_iter
    checks["feasible designs found"] = len(finite) >= max(1, n_iter // 2)
    checks["pareto front non-empty"] = len(front) > 0

    for name, ok in checks.items():
        log("check %-24s %s" % (name, "ok" if ok else "FAILED"))
    log("outputs in " + out_root)
    passed = all(checks.values())
    log("RESULT: " + ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
