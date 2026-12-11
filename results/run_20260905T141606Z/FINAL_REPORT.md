# Distributed AMR hardware-free evaluation

Run: `run_20260905T141606Z`  
Status: **complete** (8 successful steps, 166.1 s)  
Environment: Windows-11-10.0.26200-SP0, 16 logical CPUs, Python 3.13.11. GPU presence was inventoried, but GPU inference was not executed.

## Executive result

The repository's hardware-independent core is testable and the selected tests are reproducible: 18 direct behavior checks and 10 source-derived safety/command checks passed with zero failures. One explicit audit check detected the LiDAR unit defect. The experiment does **not** validate Raspberry Pi 5 load, DDS network behavior, YOLO performance, navigation/SLAM performance, or physical control accuracy.

The synthetic offload comparison moved CPU work from the parent process to a worker but did not demonstrate lower total compute: local parent CPU averaged 6.254% of total logical-CPU capacity; separated baseline parent and worker averaged 0.812% and 5.466%. Combined RSS rose from 27.01 MiB to approximately 53.06 MiB. This is evidence of workload transfer and isolation on this laptop, not Pi offload efficiency.

## Codebase architecture (source of truth)

Six ROS 2 packages were found:

| Package | Role |
|---|---|
| `pico_serial_bridge` | 921600-baud command/telemetry bridge, joint states, odometry, LiDAR scan |
| `amr_description` | Xacro/TF and RViz display |
| `distributed_vision_msgs` | detection messages |
| `pi_camera_publisher` | libcamera/GStreamer JPEG, CameraInfo, tilt feedback/TF placeholder |
| `gpu_vision_inference` | OpenCV DNN YOLO, CUDA preference/fallback, annotated output, telemetry |
| `vision_testbench` | video/webcam/test-pattern publisher for the production image contract |

The robot-core launch contains `robot_state_publisher`, serial bridge, wheel/IMU odometry, and LiDAR aggregation. There is no Nav2, SLAM Toolbox, Cartographer, planner/costmap, dynamics simulator, bag, model, video, dataset, or container definition. Therefore navigation, SLAM and planning timings requested by the research plan are category D/unavailable for this revision—not zero.

## Experiment classification and execution

| Test | Class | Status | What it establishes |
|---|---|---|---|
| CRC/framing/parser corruption, fragmentation and recovery | A | passed | Direct execution of production Python prefix |
| Exact differential-drive integration and LiDAR sweep aggregation | A | passed | Direct execution of production pure classes |
| Production `Neuro_PID.cpp` optimized host build | A | 3 trials passed | Finite/bounded forward pass on laptop CPU only |
| Command saturation/watchdog/safe-state specification | B | 10/10 passed | Source-derived deterministic model, not `main.cpp` hardware loop |
| Ideal no-slip command-to-pose trace | B | completed | Kinematic consistency only |
| In-process vs TCP-loopback process offload | B | 3 trials/condition | IPC/process separation with SHA-256 surrogate |
| Delay/jitter/loss/bandwidth matrix | B | completed | Application-layer sensitivity, not `tc`/DDS |
| 50 Hz callback schedule under 0/1/4/16 CPU workers | B | completed | Windows scheduler sensitivity, not ROS executor |
| Serial and synthetic image payload capacity | C | calculated | Arithmetic estimate only |
| ROS 2 probe, `tc/netem`, real vision telemetry | C | prepared, not run | Blocked by missing ROS 2/Linux stack/model |
| Physical control, Pi thermals/load, real network, localization accuracy | D | not run | Requires restored hardware/ground truth |

## Method

- Three trials per condition; monotonic `perf_counter_ns` timing.
- Core parser: 5,000 complete 80-byte frames per trial; other pure-class loops use 50,000 operations per trial.
- Neuro-PID: exact production C++ compiled with `g++ -O3`, one million calls per trial after a 4,913-point finite/bounds grid.
- Offload: 60 frames/condition/trial, fixed 150 KiB payload, 64 full-payload SHA-256 rounds. Random seed is fixed. Reported end-to-end time is sender timestamp to remote-compute completion.
- Jitter is `mean(|L[n]-L[n-1]|)`; latency standard deviation, P95 and P99 are separate.
- Stress: absolute-deadline 50 Hz loop, 250 ticks/trial, synthetic 256 KiB hashing workers.
- Raw CSV is retained; no failed or dropped observation is silently removed. Percentiles use linear interpolation.

## Statistical highlights

| Metric | Count | Mean | P95 | P99 | Evidence |
|---|---:|---:|---:|---:|---|
| Parser time | 3 trials | 63216.6 ns/frame | 63393.7 | 63407.1 | A, laptop |
| Neuro-PID forward pass | 3 trials | 36.637 ns/call | — | — | A, laptop C++ |
| Local surrogate latency | 180 frames | 4.505 ms | 4.732 | 4.869 | B |
| Separated loopback latency | 180 frames | 4.604 ms | 4.872 | 4.958 | B |
| Separated +50 ms | 180 frames | 57.888 ms | 59.176 | 59.842 | B |
| Separated +100 ms | 180 frames | 108.181 ms | 109.580 | 109.940 | B |
| 100 Mbit/s serialization model | 180 frames | 17.893 ms | 19.065 | 19.960 | B |
| 20 Mbit/s serialization model | 180 frames | 69.148 ms | 70.555 | 70.888 | B |
| 50 Hz lateness, 0 workers | 750 ticks | 0.347 ms | 0.611 | 0.704 | B |
| 50 Hz lateness, 16 workers | 750 ticks | 0.429 ms | 0.837 | 1.251 | B |

The 16-worker stress trials consumed approximately 15.18 CPU-core equivalents and had 0 missed 20 ms periods. This does not predict Raspberry Pi behavior.

Across all seeded loss scenarios the raw set contains 17 emulated drops. With only 180 sent frames per loss level, observed percentages are illustrative and are not estimators of DDS reliability.

Analytical results: the fixed bidirectional Pico link consumes 5.425% of 921600 baud at 50 Hz (10 serial bits/byte); a 150 KiB payload at 30 FPS is 36.864 Mbit/s before DDS/RTPS/IP/link overhead. The latter is not a measured JPEG size.

## Source findings requiring action

| Severity | ID | Impact |
|---|---|---|
| high | `LIDAR_UNIT_SCALE` | Distances are converted 10x too large; common returns exceed range_max and become +inf. |
| high | `UPSTREAM_COMMAND_HOLD` | Pico's 100 ms UART freshness watchdog cannot detect a stale upstream /cmd_vel during that hold. |
| medium | `ODOM_RECEIPT_TIMESTAMP` | Serial/ROS scheduling jitter enters wheel integration timing. |
| medium | `ODOM_ZERO_COVARIANCE` | Default all-zero covariance overstates certainty to downstream fusion/localization. |
| high | `NEURO_PID_TRAIN_DEPLOY_MISMATCH` | Training objective and deployed gain ranges are not demonstrably equivalent. |
| medium | `TRAINER_DERIVATIVE_FILTER_STATE` | The claimed firmware-equivalent training dynamics are different. |

The highest-priority checks before driving are the LiDAR unit conversion and the 2 s upstream `/cmd_vel` hold: the Pi continues refreshing the Pico UART watchdog while the application command is stale, so the 100 ms Pico watchdog cannot shorten that upstream hold.

## Defensible architectural interpretation

- Heavy semantic inference is suitable for the remote GPU only when messages carry acquisition timestamps, stale results are rejected, and the Pi owns a reduced local fallback.
- The present emulation demonstrates communication-delay sensitivity and workload relocation, not lower Pi CPU. Real break-even delay cannot be determined without YOLO/VO execution on both nodes and a task deadline/utility function.
- Serial I/O, motor control, watchdogs, TF/joint authority, minimum obstacle stop behavior, and command arbitration should remain local.
- VO used by an EKF needs bounded frame age, time synchronization and graceful source covariance inflation/removal. Current odometry uses callback receipt time and zero default covariance, so production fusion is not yet defensible.
- Best-effort/volatile/keep-last-1 plus finite lifespan is appropriate for high-rate images where freshness beats completeness. CameraInfo's reliable/transient-local/keep-last-1 contract is appropriate. Control and diagnostics need reliable QoS and explicit deadlines/liveliness if operational health depends on them.
- No conclusion can be made about SLAM stability, planner timing or navigation success because those components are absent.

## Limitations

No ROS 2 middleware, executor, DDS discovery/serialization, physical network, GPU model, GStreamer decode, camera, Pi 5, RP2040 timing, sensors or motors participated. TCP loopback and application sleeps differ materially from Linux `tc/netem`. Windows scheduling and SHA-256 do not represent AI kernels. Host C++ timing is not RP2040 timing. The ideal motion trace has no slip/noise/dynamics. Clock synchronization uncertainty was not measured because this was one host.

## Reproduction commands recorded by the run

```text
<local-install>/python.exe "<original-layout>/experiments/codebase_audit.py" --output "<original-layout>/experiments/results/run_20260905T141606Z"
<local-install>/python.exe "<original-layout>/experiments/core_logic_benchmark.py" --output "<original-layout>/experiments/results/run_20260905T141606Z" --trials 3 --iterations 5000
<local-install>/python.exe "<original-layout>/experiments/host_neuro_benchmark.py" --output "<original-layout>/experiments/results/run_20260905T141606Z" --trials 3 --iterations 1000000
<local-install>/python.exe "<original-layout>/experiments/offload_emulation.py" --output "<original-layout>/experiments/results/run_20260905T141606Z" --trials 3 --frames 60 --payload-kib 150 --rounds 64
<local-install>/python.exe "<original-layout>/experiments/control_safety_checks.py" --output "<original-layout>/experiments/results/run_20260905T141606Z"
<local-install>/python.exe "<original-layout>/experiments/stress_benchmark.py" --output "<original-layout>/experiments/results/run_20260905T141606Z" --trials 3 --duration 5.0 --workers 0,1,4,16
<local-install>/python.exe "<original-layout>/experiments/analyze_results.py" --run-dir "<original-layout>/experiments/results/run_20260905T141606Z"
<local-install>/python.exe "<original-layout>/experiments/generate_plots.py" --run-dir "<original-layout>/experiments/results/run_20260905T141606Z"
```

Linux follow-up commands and safe `tc/netem` usage are documented in `experiments/README.md`. The raw locations are this run directory: `core_checks.csv`, `core_microbenchmarks.csv`, `control_safety_checks.csv`, `motion_simulation.csv`, `neuro_pid_trials.csv`, `offload_frames.csv`, `offload_trials.csv`, `stress_ticks.csv`, `stress_trials.csv`, and `statistical_summary.csv`. Vector figures are in `figures/`.

## Required real-hardware validation

1. Calibrate the LiDAR at several known distances and correct/replay the scale before enabling obstacle avoidance.
2. Measure `/cmd_vel` loss-to-zero-PWM and physical stop distance on stands, then floor, at maximum speed; align Pi and Pico timeouts.
3. On Ubuntu Humble, build with the actual RMW, run the included ROS probe for 3×60 s, then repeat through an isolated `veth`/physical interface with `tc/netem`.
4. Run the existing academic vision launch with a versioned ONNX hash, labels, fixed video hash, GPU diagnostics and CPU fallback. Record decode/inference/postprocess/total, thermals, clocks and power.
5. Add Nav2/SLAM configuration or a pinned bag/simulator with ground truth before reporting planning time, map rate or localization error.
6. Perform laptop disconnect/reconnect and stale-result tests while confirming local safety remains independent of DDS.
