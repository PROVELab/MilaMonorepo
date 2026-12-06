# Simulation and Perception Benchmarking

Both machines must be connected through Tailscale.

## 1. Launch Isaac Sim (Simulation Computer)

Navigate to the repository:

```bash
cd ~/MilaMonorepo
```

Local (your own Linux computer):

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

For remote simulation, connect through WebRTC.

Open `benchmarking.usd`, allow Python scripts, and press Play.

For local simulation, save the simulation IP printed in the terminal.

## 2. Launch Perception (Jetson AGX)

Navigate to the repository:

```bash
cd ~/MilaMonorepo-cameras
```

Remote simulation:

```bash
bash deployment/launch_jetson.sh perception
```

Local simulation:

```bash
SIM_IP=YOUR_SIM_IP bash deployment/launch_jetson.sh perception
```

Replace `YOUR_SIM_IP` with the simulation computer's printed Tailscale IP.

Viewer: http://100.107.219.14:8765

- Red boxes: Ground truth
- Green boxes: YOLO detections

## 3. Accuracy Benchmark (Jetson AGX)

Keep perception running and open a **new AGX terminal**:

```bash
cd ~/MilaMonorepo-cameras
bash deployment/launch_jetson.sh accuracy 60
```

Measures:

- True positives, false positives, and false negatives
- Recall
- False discovery rate
- Mean matched IoU
- Per-camera and overall accuracy
- PASS, FAIL, or INCOMPLETE

The accuracy benchmark uses the existing perception detections without launching another detector. The camera viewer remains running during benchmarking.

## 4. Performance Benchmark (Jetson AGX)

Stop perception with `Ctrl+C` and ensure the accuracy benchmark has finished before launching the performance benchmark.

Remote simulation:

```bash
bash deployment/launch_jetson.sh performance 60
```

Local simulation:

```bash
SIM_IP=YOUR_SIM_IP bash deployment/launch_jetson.sh performance 60
```

Measures:

- FPS
- Inference latency
- GPU utilization
- GPU memory usage

## Important Notes

- Keep Isaac Sim running and playing throughout benchmarking.
- Keep perception running during accuracy benchmarking.
- Stop perception before starting performance benchmarking to avoid running multiple detectors and TCP receivers.
- `60` is the benchmark duration in seconds.
- Accuracy benchmarking uses the active perception detector.
- Performance benchmarking uses the standalone single-image TensorRT engine.
- Restart perception after performance benchmarking to reopen the viewer.
- Local simulation requires Isaac Sim installed on your own Linux computer.
- Isaac Sim defaults to `/opt/isaacsim`. If installed elsewhere, specify the installation directory using `ISAAC_PATH`.
- If Isaac Sim fails to initialize the GPU, run `nvidia-smi` on the simulation computer to check the NVIDIA driver.