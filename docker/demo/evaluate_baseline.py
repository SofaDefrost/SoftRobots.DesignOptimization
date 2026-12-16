"""Evaluate the baseline SensorFinger design headless (gmsh meshing + SOFA simulation).

Usage: python3 evaluate_baseline.py <toolbox_dir> [optimization_problem_id]

Runs one simulation of the baseline (default) design variables of the chosen optimization
problem and prints the deformation volume of the distal cavity (VolumeSensibility, mm^3 = uL),
the penalized metric optimized by problem 0, the initial cavity volume and the absolute bending
angle of the finger tip, as one line "[baseline] {json}".
"""
import importlib
import json
import math
import os
import sys


def main():
    toolbox_dir = os.path.abspath(sys.argv[1])
    op = sys.argv[2] if len(sys.argv) > 2 else "0"
    sys.path.insert(0, toolbox_dir)
    os.chdir(toolbox_dir)

    opt_lib = importlib.import_module("Models.SensorFinger.OptimizationConfigs.Config_" + op)
    tools = importlib.import_module("Applications.FitnessEvaluationTools")
    scene_lib = importlib.import_module("Models.SensorFinger.SensorFinger")

    objectives = ["VolumeSensibility", "PenalizedVolumeSensibility", "InitialVolume",
                  "AbsoluteBendingAngle"]

    class BaselineConfig(opt_lib.OptimizationConfig):
        """Problem config with extra objectives reported, same simulation (80 steps)."""

        def get_objective_data(self):
            return {name: ["maximize", 80] for name in objectives}

        def get_assessed_together_objectives(self):
            return [objectives]

    config = BaselineConfig()
    config.set_cache_mode(in_optimization_loop=True)
    config.set_currently_assessed_objectives(objectives)
    scores = tools.simulation_loop(config, scene_lib)
    result = {name: float(value) for name, value in zip(objectives, scores)}
    result["AbsoluteBendingAngle_deg"] = math.degrees(result["AbsoluteBendingAngle"])
    result["design_variables"] = {name: float(values[0])
                                  for name, values in config.get_design_variables().items()}
    print("[baseline] " + json.dumps(result))
    return 0 if len(scores) == len(objectives) and all(math.isfinite(s) for s in scores) else 1


if __name__ == "__main__":
    sys.exit(main())
