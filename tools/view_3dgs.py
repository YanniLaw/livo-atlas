#!/usr/bin/env python3
"""Start the CUDA worker and open the viewer during a SLAM replay."""

import argparse
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import tempfile
import time

import yaml


REPO = Path(__file__).resolve().parents[1]


def create_run(output):
    if output is None:
        runs = Path.cwd() / "3dgs-runs"
        runs.mkdir(exist_ok=True)
        return Path(tempfile.mkdtemp(prefix="run-", dir=runs))
    run = output.expanduser().resolve()
    run.mkdir(mode=0o700, parents=True)
    return run


def write_configs(run, socket_path):
    config = REPO / "config"
    backend = yaml.safe_load((config / "backend.yaml").read_text())
    backend["use_sim_time"] = True
    backend["output"]["directory"] = str(run / "slam")
    backend["keyframes"]["enabled"] = True
    backend["submaps"].update(enabled=True, mode="online")
    backend["loop_closure"]["enabled"] = True
    backend["pose_graph"]["enabled"] = True
    global_output = backend.setdefault("global_output", {})
    global_output["enabled"] = True
    global_output.setdefault("trajectory", {})["enabled"] = True
    backend_path = run / "backend.yaml"
    backend_path.write_text(yaml.safe_dump(backend))

    settings = yaml.safe_load((config / "gaussian.yaml").read_text())
    settings["gaussian"].update(
        enabled=True,
        persist_submaps=True,
        free_camera_enabled=True,
        socket_path=str(socket_path),
        output_directory=str(run / "gaussian"),
        shutdown_timeout_ms=30000,
    )
    gaussian_path = run / "gaussian.yaml"
    gaussian_path.write_text(yaml.safe_dump(settings))
    return backend_path, gaussian_path


def wait_for_path(path, worker):
    while worker.poll() is None:
        if path.exists():
            return True
        time.sleep(0.1)
    return False


def stop_process(process):
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def run_session(worker_python, run, launch):
    with tempfile.TemporaryDirectory(prefix="livo-3dgs-") as private_dir:
        socket_path = Path(private_dir) / "worker.sock"
        backend, gaussian = write_configs(run, socket_path)
        worker_env = dict(os.environ, PYTHONNOUSERSITE="1", OMP_NUM_THREADS="1",
                          OPENBLAS_NUM_THREADS="1")
        worker_env.pop("PYTHONPATH", None)
        worker = subprocess.Popen(
            [worker_python, REPO / "tools/3dgs_probe/online_worker.py",
             "--config", gaussian], env=worker_env, start_new_session=True)
        viewer = None
        try:
            if not wait_for_path(socket_path, worker):
                raise RuntimeError(
                    f"CUDA worker exited before listening (status {worker.returncode})")
            print("Start SLAM in a sourced terminal, then play the bag.", flush=True)
            print(shlex.join([*launch, f"backend_config:={backend}",
                              f"gaussian_config:={gaussian}"]), flush=True)

            keyframes = run / "slam/keyframes"
            # The first committed frame appears after calibration has been written.
            if not wait_for_path(keyframes / "frames/0/frame.yml", worker):
                return worker.returncode
            viewer = subprocess.Popen(
                [sys.executable, "-m", "tools.gaussian_viewer", "--calibration",
                 keyframes / "dataset.yml"], cwd=REPO, start_new_session=True)
            return worker.wait()
        finally:
            stop_process(viewer)
            stop_process(worker)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker-python", type=Path, default=os.getenv("LIVO_PYTHON"),
                        help="Python in the CUDA environment (default: LIVO_PYTHON)")
    parser.add_argument("--output", type=Path,
                        help="New run directory (default: under ./3dgs-runs)")
    args = parser.parse_args()
    ros_version = os.getenv("ROS_VERSION")
    if ros_version == "1":
        launch = ["roslaunch", "livo_atlas", "mapping_avia.launch", "rviz:=false"]
    elif ros_version == "2":
        launch = ["ros2", "launch", "livo_atlas", "mapping_avia.launch.py",
                  "use_sim_time:=true"]
    else:
        parser.error("Source the ROS and LIVO Atlas workspace setup files first")
    if args.worker_python is None:
        parser.error("Set --worker-python or LIVO_PYTHON to the CUDA Python path")
    # Keep the interpreter's venv symlink so Python can locate pyvenv.cfg.
    worker_python = args.worker_python.expanduser().absolute()
    if not worker_python.is_file() or not os.access(worker_python, os.X_OK):
        parser.error(f"Cannot run CUDA Python at {worker_python}")

    try:
        run = create_run(args.output)
        print(f"Run directory {run}", flush=True)
        return run_session(worker_python, run, launch)
    except (OSError, RuntimeError) as error:
        parser.exit(1, f"{error}\n")
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
