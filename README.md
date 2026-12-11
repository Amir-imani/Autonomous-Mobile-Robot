# Autonomous Mobile Robot

Thesis project: **Design and Construction of a Mobile Robot with Intelligent Path Planning in Dynamic Environments**.

This repository contains the code, electronic design sources, and mechanical models for a differential-drive mobile robot. The software separates time-sensitive low-level control (RP2040), on-board ROS 2 integration (Raspberry Pi 5), and a CUDA-capable external-compute vision architecture.

### Undergraduate Thesis

**Amirali Imanipanah**  
University of Isfahan  
B.Sc. in Electrical Engineering — Electronics

**[Download the final thesis PDF](https://github.com/Amir-imani/Autonomous-Mobile-Robot/releases/download/thesis-v1.0.1/Amirali-Imanipanah-BSc-Thesis.pdf)** · [Thesis release thesis-v1.0.1](https://github.com/Amir-imani/Autonomous-Mobile-Robot/releases/tag/thesis-v1.0.1)

## Start here

- **[Software architecture and complete source guide](docs/SOFTWARE_GUIDE.md)** — subsystem flow, source-file descriptions, dependencies, how to navigate/run the code, and evidence limitations.
- **[Appendix A source index](docs/APPENDIX_CODE_INDEX.md)** — compact software source links for the thesis.
- **[Appendix B electrical design index](docs/APPENDIX_HARDWARE_INDEX.md)** — five circuit schematics, KiCad projects, PCB layouts and available fabrication outputs.
- **[Appendix C mechanical design index](docs/APPENDIX_MECHANICAL_INDEX.md)** — SolidWorks parts, drawings, manufacture quantities and materials.
- **[Code overview](code/README.md)** — package entry points.
- **[Experimental methodology](code/experiments/README.md)** — reproducible source checks, host emulations and hardware prerequisites.
- **[Build and reproduction guide](docs/BUILD_AND_REPRODUCE.md)** — pinned firmware build and clean-workspace instructions.
- **[Historical host evidence](results/README.md)** — run data and provenance.

## Repository layout

```text
code/
  firmware/pico/       RP2040 firmware, drivers, Neuro-PID training
  ros2/                Six ROS 2 packages: bridge, model, camera, GPU inference, messages, testbench
  experiments/         Source checks, host benchmarks, controlled emulation and analysis
hardware/              KiCad schematics, PCBs and manufacturing outputs
mechanical/            CAD and exported mechanical drawings
results/               Historical host results and publication manifest
docs/                  Appendix index and architecture guide
```

## Implementation scope and evidence

The robot was built, and motor control was tested physically during development. The thesis documents initial mapping work and an RViz capture. These records do not establish comprehensive SLAM validation. Autonomous route planning did not reach execution on the robot.

The source includes wheel control, a Pico–Pi bridge, wheel odometry, LiDAR aggregation, compressed-image publication and a GPU-capable inference node. Chapter 7 reports host software tests and emulation. It includes no measured physical GPU inference or physical safety performance. The trained ONNX runtime input is external.

## Thesis source snapshots

[thesis-v1.0.0](https://github.com/Amir-imani/Autonomous-Mobile-Robot/tree/b998a1307af72fd7e158818a2cbd54250ba0901f) is the historical public pin. [thesis-v1.0.1](https://github.com/Amir-imani/Autonomous-Mobile-Robot/releases/tag/thesis-v1.0.1) restores archived source and provides the matching Chapter 7 [historical evidence](results/README.md). Cite the [reviewed commit](https://github.com/Amir-imani/Autonomous-Mobile-Robot/commit/d2a0c210cdccccf4657eda384b2043d8f711c67d) and its matching public tag.

The ROS package metadata retains author attribution and uses an email placeholder. Maintenance questions can go to the project's [GitHub issues](https://github.com/Amir-imani/Autonomous-Mobile-Robot/issues).
