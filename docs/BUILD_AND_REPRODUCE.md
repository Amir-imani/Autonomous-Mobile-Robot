# Build and reproduce the software

## Pico firmware

The archived [firmware configuration](../code/firmware/pico/platformio.ini) preserves the original settings, including the host-specific `upload_port = E:`. Its INA219 registry constraint could not be resolved during candidate validation. The [pinned build configuration](../code/firmware/pico/platformio.repro.ini) selects the verified platform commit and explicit INA219 0.1.5 and INA226 0.6.6 upstream archives. Their inputs matched the archived libraries after line-ending normalization.

From the repository root, build with PlatformIO Core 6.1.19 or a compatible environment.

```sh
cd code/firmware/pico
pio run --project-conf platformio.repro.ini -e pico
```

This configuration linked the ELF and generated a UF2 in candidate validation. Use a disposable checkout for outputs. Uploading is a separate operation. Select the actual upload port locally before any later deployment. Historical flash and deployment records remain incomplete.

## ROS 2 workspace

The target environment is Ubuntu with ROS 2 Humble development tools. The six packages are under [code/ros2](../code/ros2/). Set `AMR_REPO` to the absolute path of this checkout before running the following from a fresh workspace in a sourced Humble environment.

```bash
mkdir -p ~/amr_workspace
cd ~/amr_workspace
rosdep install --from-paths "$AMR_REPO/code/ros2" --ignore-src --rosdistro humble -y
colcon build --base-paths "$AMR_REPO/code/ros2"
source install/setup.bash
ros2 pkg executables pico_serial_bridge
ros2 launch pico_serial_bridge robot_core.launch.py --show-args
```

Use `--show-args` for launch discovery without starting nodes. Verify ROS, serial, GStreamer, camera and OpenCV dependencies and set actual device parameters before runtime tests. The Windows validation host had no ROS 2, colcon, WSL Linux distribution or CUDA/OpenCV ROS build environment. A full Ubuntu build and launch remain to be validated.

The GPU launch takes a compatible YOLO detection ONNX file via `model_path` and optional `labels_path`. Defaults are `require_gpu=true` and `allow_cpu_fallback=false`. Enabling fallback is an explicit choice. nvJPEG is optional. The [ROS Jazzy LaserScan definition](https://docs.ros.org/en/ros2_packages/jazzy/api/sensor_msgs/msg/LaserScan.html) is a message-contract reference. It does not identify the historical runtime distribution.

## Historical host campaign

Use the `amr-thesis-v1.0.1-reproduction.zip` asset in a disposable extraction. It preserves the original directory layout. Install a host `g++` on PATH and run with Python 3.12. Use a new output directory.

```sh
python experiments/run_all.py --output ../amr-reproduction-output
```

The [curated experiment directory](../code/experiments/) remains available for checkout-specific checks. Use the separate bundle for the Chapter 7 procedure. The archived final-report generator expects the 150 KiB payload; using a different payload can leave the final Markdown report incomplete even when all eight data, analysis and plot steps succeed. Compare new runs with the [historical data and provenance](../results/README.md) without substituting new timing values for the archived measurements.
