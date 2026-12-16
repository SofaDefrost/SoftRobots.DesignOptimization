"""Run the toolbox's main.py with a fix for a hang in mesh generation.

Usage (from the toolbox directory): python3 sdo_main.py <main.py arguments>

GmshDesignOptimization.run_with_timeout (Models/BaseConfig.py) runs gmsh in a child process
and then calls result_queue.get() without a timeout. When gmsh raises inside the child (an
infeasible geometry, e.g. at the bounds explored by the sensitivity analysis), the child exits
without putting a result and the parent blocks forever. The replacement below keeps the same
behaviour (10 s limit, exception on failure) but raises instead of blocking, so that the caller
penalizes the design (optimization) or retries a nearby value (sensitivity analysis).
"""
import multiprocessing
import os
import queue
import runpy
import sys


def run_with_timeout(self, target_func, args, timeout):  # pylint: disable=unused-argument
    """Run target_func(**args) in a child process; raise if it fails or exceeds timeout."""
    result_queue = multiprocessing.Queue()

    def target_with_result(q):
        q.put(target_func(**args))

    process = multiprocessing.Process(target=target_with_result, args=(result_queue,))
    process.start()
    try:
        result = result_queue.get(timeout=timeout)
    except queue.Empty:
        result = None
    process.join(1)
    if process.is_alive():
        process.terminate()
        process.join()
    if result is None:
        print("Shape generation failed or took too much time (exit code %s)."
              % process.exitcode)
        raise RuntimeError("gmsh shape generation failed")
    print("Shape generation went well.")
    return result


def main():
    toolbox_dir = os.getcwd()
    sys.path.insert(0, toolbox_dir)
    sys.path.insert(1, os.path.join(toolbox_dir, "Models"))
    # Config modules import the class both as "BaseConfig" and "Models.BaseConfig".
    for name in ("BaseConfig", "Models.BaseConfig"):
        module = __import__(name, fromlist=["GmshDesignOptimization"])
        module.GmshDesignOptimization.run_with_timeout = run_with_timeout
    sys.argv = [os.path.join(toolbox_dir, "main.py")] + sys.argv[1:]
    runpy.run_path(sys.argv[0], run_name="__main__")


if __name__ == "__main__":
    main()
