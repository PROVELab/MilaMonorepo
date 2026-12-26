#!/usr/bin/env python3
"""Launch the Isaac Sim perception and localization nodes in one Pixi terminal."""

import argparse
from datetime import datetime
from importlib.util import find_spec
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time


def copy_output(label, pipe, path, print_lock):
    with pipe, path.open("w", encoding="utf-8", buffering=1) as log:
        for line in pipe:
            log.write(line)
            with print_lock:
                print(f"[{label}] {line}", end="", flush=True)


def stop_processes(processes):
    for process in processes:
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + 5
    for process in processes:
        try:
            process.wait(timeout=max(0, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--viewer", action="store_true",
                        help="also start mila_path_viewer.py on localhost port 8766")
    parser.add_argument("--trial-fusion", action="store_true",
                        help="use the patched Map fusion build")
    parser.add_argument("--cloud-qos", choices=("best_effort", "reliable"),
                        help="set trial fusion's cloud reliability and enable its counters")
    map_modes = parser.add_mutually_exclusive_group()
    map_modes.add_argument("--map-unknown-bounds", action="store_true",
                           help="use map_world.txt and localization to bound unknown-size Map cones")
    map_modes.add_argument("--map-unknown-footprints", action="store_true",
                           help="publish clipped world footprints for unknown-size Map cones")
    parser.add_argument("--workspace", type=Path, default=Path.home() / "mila-ros-integration")
    parser.add_argument("--repo", type=Path, default=Path.home() / "MilaLocalizationIntegration")
    parser.add_argument("--weights", type=Path, default=Path.home() / "mila-weights/cone_v11m.pt")
    args = parser.parse_args()
    if args.cloud_qos and not args.trial_fusion:
        parser.error("--cloud-qos requires --trial-fusion")
    if args.map_unknown_bounds and not args.trial_fusion:
        parser.error("--map-unknown-bounds requires --trial-fusion")
    if args.map_unknown_footprints and not args.trial_fusion:
        parser.error("--map-unknown-footprints requires --trial-fusion")

    workspace = args.workspace.expanduser().resolve()
    stack = args.repo.expanduser().resolve() / "autonomous_drive_stack"
    weights = args.weights.expanduser().resolve()
    detector = stack / "perception/detector_node.py"
    fusion_build = "fusion-build-sparse-test" if args.trial_fusion else "fusion-build"
    fusion = workspace / fusion_build / "mila_ros"
    fusion_command = [fusion, "--ros-args", "-p", "calibration_scene:=Map"]
    output_topic = (
        "/fusion/detections_footprint_test" if args.map_unknown_footprints
        else "/fusion/detections_sparse_test"
    )
    if args.trial_fusion:
        fusion_command.extend([
            "-r", "__node:=fusion_sparse_test",
            "-p", "map_cone_sparse_bounds:=true",
            "-p", "left.min_detection_confidence:=0.37",
            "-p", f"output_topic:={output_topic}",
        ])
    if args.cloud_qos:
        fusion_command.extend([
            "-p", f"cloud_reliability:={args.cloud_qos}",
            "-p", "cloud_diagnostics:=true",
        ])
    imu = stack / "simulation/localization/imu_noise_injector.py"
    magnetometer = stack / "simulation/localization/magnetometer_simulator.py"
    mag_config = stack / "simulation/ros_integration/calibrated-mag.xml"
    localizer = workspace / "build-sim-ros/sim_localization_pose"
    viewer = workspace / "mila_path_viewer.py"
    python = sys.executable

    services = {
        "detector": [python, "-u", detector, "--ros-args", "-p", f"weights:={weights}"],
        "fusion": fusion_command,
        "imu": [python, "-u", imu],
        "magnetometer": [python, "-u", magnetometer, "--ros-args", "-p", f"config_file:={mag_config}"],
        "localizer": [localizer],
    }
    required = [detector, weights, fusion, imu, magnetometer, mag_config, localizer]
    if args.map_unknown_bounds or args.map_unknown_footprints:
        map_file = workspace / "map_world.txt"
        required.append(map_file)
        fusion_command.extend(["-p", f"map_unknown_bounds_file:={map_file}"])
    if args.map_unknown_footprints:
        fusion_command.extend(["-p", f"map_unknown_footprints_topic:={output_topic}_footprints"])
    if args.viewer:
        services["viewer"] = [python, "-u", viewer, "--port", "8766"]
        required.append(viewer)
    missing = [path for path in required if not path.is_file()]
    if missing:
        parser.exit(1, "Missing files:\n" + "".join(f"  {path}\n" for path in missing))
    if find_spec("rclpy") is None:
        parser.exit(1, "Run this with pixi run python from the Mila ROS environment.\n")

    log_root = workspace / "sensor-logs"
    log_root.mkdir(exist_ok=True)
    log_dir = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=log_root))
    print(f"Logs are in {log_dir}", flush=True)

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    print_lock = threading.Lock()
    processes = {}
    readers = []
    exit_status = 0
    try:
        for label, command in services.items():
            if stop.is_set():
                break
            log_path = log_dir / f"{label}.log"
            process = subprocess.Popen(
                command, cwd=workspace, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding="utf-8", errors="replace", bufsize=1, start_new_session=True,
            )
            processes[label] = process
            reader = threading.Thread(
                target=copy_output, args=(label, process.stdout, log_path, print_lock), daemon=True
            )
            readers.append(reader)
            reader.start()
            with print_lock:
                print(f"Started {label} (PID {process.pid})", flush=True)

        active = dict(processes)
        while not stop.wait(0.2):
            for label, process in list(active.items()):
                status = process.poll()
                if status is None:
                    continue
                active.pop(label)
                with print_lock:
                    print(f"{label} exited with status {status}. See {log_dir / (label + '.log')}.",
                          file=sys.stderr, flush=True)
                if label != "viewer":
                    exit_status = 1
                    stop.set()
                    break
    except OSError as error:
        print(f"Startup failed: {error}", file=sys.stderr)
        exit_status = 1
    finally:
        stop_processes(processes.values())
        for reader in readers:
            reader.join(timeout=1)
        print(f"Launcher stopped. Logs are in {log_dir}", flush=True)
    return exit_status


if __name__ == "__main__":
    raise SystemExit(main())
