# Simulation and Perception Benchmarking

Both machines must be connected through Tailscale.

## 1. Launch Isaac Sim (Simulation Computer)

Navigate to the repository:

```bash
cd ~/MilaMonorepo
```

Local:
```bash
bash deployment/launch_simulation.sh local
```

Remote (Tom):
```bash
bash deployment/launch_simulation.sh remote t
```

Remote (Nicolas):
```bash
bash deployment/launch_simulation.sh remote n
```

Open `benchmarking.usd`, allow Python scripts, and press Play.

## 2. Launch Perception (Jetson AGX)

Navigate to the repository:

```bash
cd ~/MilaMonorepo-cameras
```

Launch perception:

```bash
bash deployment/launch_jetson.sh perception
```

Viewer: http://100.107.219.14:8765

- Red boxes: Ground truth
- Green boxes: YOLO detections

## 3. Accuracy Benchmark (Jetson AGX)

```bash
bash deployment/launch_jetson.sh accuracy 60
```

Measures recall, false detection rate, and IoU.

## 4. Performance Benchmark (Jetson AGX)

```bash
bash deployment/launch_jetson.sh performance 60
```

Measures FPS, inference latency, GPU utilization, and memory usage.

## Important Notes

- Stop the current Jetson launcher with `Ctrl+C` before switching modes to avoid running multiple detectors.
- Keep Isaac Sim running and playing during benchmarking.
- `60` is the benchmark duration in seconds.
- Benchmarks currently use the single-image TensorRT engine.
- Restart perception after benchmarking to reopen the viewer.