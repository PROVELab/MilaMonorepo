# Simulation and Perception Benchmarking

Both machines must be connected through Tailscale.

## 1. Launch Isaac Sim (Simulation Computer — Terminal 1)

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

Open `benchmarking.usd`, allow Python scripts, and press Play. Keep Terminal 1 running.

## 2. Launch Perception (Jetson AGX — Terminal 2)

```bash
cd ~/MilaMonorepo-cameras
bash deployment/launch_jetson.sh perception
```

Viewer: http://100.107.219.14:8765

- Red boxes: Ground truth
- Green boxes: YOLO detections

## 3. Benchmarking with the Viewer

### Step 1: Launch Standalone Viewer (Jetson AGX — Terminal 2)

Stop perception with `Ctrl+C`, then run:

```bash
cd ~/MilaMonorepo-cameras
bash deployment/launch_jetson.sh viewer
```

Open http://100.107.219.14:8765 and keep Terminal 2 running.

### Step 2: Launch Benchmark (Jetson AGX — Terminal 3)

Open a new AGX terminal:

```bash
cd ~/MilaMonorepo-cameras
```

**Accuracy benchmark:**

```bash
bash deployment/launch_jetson.sh accuracy 60
```

Measures recall, false detection rate, and IoU.

**OR performance benchmark:**

```bash
bash deployment/launch_jetson.sh performance 60
```

Measures FPS, inference latency, GPU utilization, and memory usage.

## Terminal Overview

| Terminal | Machine | Purpose |
|---|---|---|
| 1 | Simulation Computer | Isaac Sim |
| 2 | Jetson AGX | Standalone Viewer |
| 3 | Jetson AGX | Accuracy or Performance Benchmark |

## Important Notes

- Keep Isaac Sim running and playing during benchmarking.
- Run only one benchmark at a time.
- `60` is the benchmark duration in seconds.
- Stop the standalone viewer before restarting perception mode.
- Benchmark detection visualization is not yet verified.
- For accurate performance measurements, run without the standalone viewer.
- Benchmarks currently use the single-image TensorRT engine.