# PROVE Autonomous Drive Stack

## Run the simulation demo

Prerequisites: Isaac Sim, ROS 2 Humble, `colcon`, and the localization
and perception dependencies described in their respective READMEs.
## Isaac Sim stages

1. Both stages use the same camera, LiDAR, IMU, magnetometer, and
ground-truth pipelines:

- **`simulation/isaac_stage/Map.usda`** — runs the automatic drive
  test when you press Play. Edit
  `simulation/localization/mila_vehicle_drive_test.py` to change
  the test.
- **`simulation/isaac_stage/Map_manual.usda`** — lets you drive
  the vehicle manually. The automatic drive graph is disabled.

2. From `autonomous_drive_stack`, run:

   ```bash
   ./start_full_demo.sh
   ```

3. Press **Play** in Isaac Sim. Open the viewer URL printed in the
   terminal to see the camera feeds.

Press **Stop** in Isaac Sim to reset the drive. Press **Ctrl+C** in the
terminal to stop the localization and perception processes.

To change the drive test used by `Map.usda`, edit
[`simulation/localization/mila_vehicle_drive_test.py`](simulation/localization/mila_vehicle_drive_test.py).

ROS 2 must be configured to communicate between Isaac Sim and the
machine running the script.

For setup details and sensor-interface usage, see
[`simulation/localization/README.md`](simulation/localization/README.md)
and [`perception/README.md`](perception/README.md).

# Autonomous Drive Stack

A modular C++ autonomy stack featuring real-time Ouster LiDAR integration, point cloud processing, and sensor capture/playback capabilities.

<<<<<<< HEAD
For the tested remote Isaac Sim + Tailscale/WebRTC workflow without a system
ROS installation, follow the [Pixi ROS setup and fusion test guide](sensorFusion/README.md).
It includes the project-specific ROS Jazzy environment, build, cone detector,
browser viewer, and ROS topic checks.

The camera ROS 2 nodes live in `perception/`. The C++ LiDAR and sensor fusion
components live in `lidar/` and `sensorFusion/`, each with its own `src/` and
`include/` directories; `src/main.cpp` remains the sensor configuration entry
point. All C++ targets are built by this directory's `CMakeLists.txt`.
See [the perception connection map](perception/README.md#connection-to-lidar-and-sensor-fusion)
for message interfaces and the current runtime wiring.
=======
The [path creation planner](pathCreation/README.md) can be built independently
of the Ouster SDK. Its README describes the occupancy-grid input, path output,
vehicle configuration, and the remaining perception and controls integration.
>>>>>>> review-pr-43

---

## Prerequisites

Building this stack requires:

1. **System Build Tools** (C++17/23 capable compiler, CMake 3.19+, Ninja or Make, extraction tools).
2. **vcpkg** (Manifest mode handles C++ dependencies including Ceres, Eigen, spdlog, and Ouster SDK requirements).

---

### Linux

#### 1. Install System Dependencies

Run the command corresponding to your distribution:

**Ubuntu 22.04 / 24.04 / Debian:**

```bash
sudo apt update && sudo apt install -y \
    build-essential \
    cmake \
    ninja-build \
    git \
    curl \
    zip \
    unzip \
    tar \
    pkg-config \
    gfortran
```

**Fedora:**

```bash
sudo dnf install -y \
    @development-tools \
    cmake \
    ninja-build \
    git \
    curl \
    zip \
    unzip \
    tar \
    pkgconf-pkg-config \
    gcc-gfortran
```

**Arch Linux:**

```bash
sudo pacman -S --needed \
    base-devel \
    cmake \
    ninja \
    git \
    curl \
    zip \
    unzip \
    tar \
    pkgconf \
    gcc-fortran
```

#### 2. Install vcpkg

Clone and bootstrap `vcpkg` in your home directory:

```bash
git clone https://github.com/microsoft/vcpkg.git "$HOME/vcpkg"
"$HOME/vcpkg/bootstrap-vcpkg.sh"
```

---

### macOS (Apple Silicon & Intel)

macOS is supported for algorithm development, visualization, and offline `.pcap` playback.

#### 1. Install System Dependencies

AppleClang does not provide OpenMP by default (required by Ceres and Ouster mapping). Install LLVM OpenMP alongside CMake and Ninja via Homebrew:

```zsh
# Install Xcode Command Line Tools if not already present
xcode-select --install

# Install build dependencies
brew install cmake ninja git curl pkg-config libomp
```

#### 2. Install vcpkg

```zsh
git clone https://github.com/microsoft/vcpkg.git "$HOME/vcpkg"
"$HOME/vcpkg/bootstrap-vcpkg.sh"
```

> **Note on Physical Hardware:** Offline `.pcap` playback works out of the box. Capturing live Ethernet packets directly from a physical Ouster LiDAR requires root permissions for Berkeley Packet Filter devices (`/dev/bpf*`).

---

### Windows (WSL2 Required)

Native Windows compilation is **not supported** due to POSIX networking, threading, and symlink constraints in the autonomy stack. You must use **WSL2** (Ubuntu).

#### 1. Install WSL2

Open PowerShell as Administrator and run:

```powershell
wsl --install -d Ubuntu
```

Restart your computer if prompted by Windows.

#### 2. Setup Inside WSL2

1. Launch your **Ubuntu** terminal.
2. **Important:** Clone this repository inside your Linux home directory (`~/` or `/home/<username>/`), **never** on the Windows mount (`/mnt/c/...`). Storing code on `/mnt/c/` causes symlink failures and 5–10× slower compile times.
3. Follow the [Ubuntu / Debian instructions](#linux) above to install tools and bootstrap `vcpkg`.

#### 3. Live LiDAR Streaming on Windows 11

If connecting to a physical LiDAR via Ethernet, enable mirrored networking so WSL2 receives incoming UDP packets:

Add the following to `C:\Users\<YourUsername>\.wslconfig`:

```ini
[wsl2]
networkingMode=mirrored
```

Apply the change by running this in PowerShell: `wsl --shutdown`.

---

## Getting Started

### 1. Clone the Repository

Clone the repository recursively to pull in all required submodules (including `third_party/ouster-sdk`):

```bash
git clone --recursive git@github.com:PROVELab/MilaMonorepo.git
cd autonomous_drive_stack
```

If you already cloned without submodules, fetch them manually:

```bash
git submodule update --init --recursive thirdparty/ouster-sdk
```

### 2. Configure Local User Preset

This repository uses `CMakePresets.json` (shared configuration) and `CMakeUserPresets.json` (personal path overrides, gitignored).

Copy the template:

```bash
cp CMakeUserPresets.json.example CMakeUserPresets.json
```

Verify that `CMakeUserPresets.json` points to your `vcpkg` location:

```json
{
  "version": 3,
  "configurePresets": [
    {
      "name": "default",
      "inherits": "vcpkg",
      "environment": {
        "VCPKG_ROOT": "$penv{HOME}/vcpkg"
      }
    },
    {
      "name": "build-examples",
      "inherits": "default",
      "cacheVariables": {
        "BUILD_EXAMPLES": "ON",
        "BUILD_VIZ": "ON",
        "BUILD_PERCEPTION": "ON"
      }
    }
  ]
}
```

### 3. Build the Project

You can compile using standard CMake presets or leverage the project's just automation tasks:

#### Option A: Using just Automation (Recommended)

```bash
# Build the main autonomy stack
just build

# Build examples to test that the Ouster SDK is properly built
just build_examples

# Run the OSF reader test example with sample data
just run_example
```

#### Option B: Using CMake Directly

```bash
# Configure CMake and compile using the default preset:
cmake --preset=default

# Compile project binaries
cmake --build build
```

---

## Editor & LSP Configuration

Language servers (`clangd`, `ccls`) require `compile_commands.json` to resolve `#include` paths. This project automatically generates `build/compile_commands.json`.

### Neovim

Avoid root symlink conflicts by letting your LSP read directly from `build/`:

#### Option A: Project `.clangd` (Recommended)

A `.clangd` file in the project root directs the language server to the compilation database:

```yaml
CompileFlags:
  CompilationDatabase: "build"
```

#### Option B: `cmake-tools.nvim`

Set `action = 'lsp'` in your `cmake-tools.nvim` setup so it injects the database into `clangd` directly in memory without creating root symlinks:

```lua
cmake_compile_commands_options = {
  action = 'lsp',
}
```

### VS Code

Open `.vscode/settings.json` in your workspace:

```json
{
  "cmake.copyCompileCommands": null,
  "clangd.arguments": ["--compile-commands-dir=${workspaceFolder}/build"],
  "C_Cpp.default.compileCommands": "${workspaceFolder}/build/compile_commands.json"
}
```

---

## Troubleshooting

### GCC 15 / 16 `-Wtemplate-body` Errors

GCC 15+ enables strict early template body checking by default, which can cause template compilation errors in older library headers. The root `CMakeLists.txt` automatically appends `-Wno-template-body` when GCC 15 or newer is detected.

### Missing Submodules

If the compiler cannot find `<ouster/...>` headers:

```bash
git submodule update --init --recursive thirdparty/ouster-sdk
```

### Resetting Build State

If CMake cache gets corrupted or dependencies need to be reloaded from scratch:

```bash
rm -rf build vcpkg_installed compile_commands.json
cmake --preset=default
```
