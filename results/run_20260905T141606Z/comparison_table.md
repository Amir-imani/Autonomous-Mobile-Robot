# Comparison table

| Scenario | Evidence | Mean latency (ms) | P95 (ms) | Interpretation |
|---|---|---:|---:|---|
| Monolithic in-process | B: host emulation | 4.505 | 4.732 | Same-process SHA-256 surrogate |
| Distributed loopback baseline | B: host emulation | 4.604 | 4.872 | Adds TCP, copy, IPC, and scheduling |
| Distributed +100 ms input delay | B: application emulation | 108.181 | 109.580 | Controlled delay; not tc/DDS |

This table is not evidence of Pi 5, ROS 2 DDS, GPU inference, or physical robot performance.
