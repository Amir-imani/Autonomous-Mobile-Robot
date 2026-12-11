# Historical host experiment results

Chapter 7 uses the September 5, 2026 run `run_20260905T141606Z`. Its [staged data and metadata](run_20260905T141606Z/) were checked against the original `e.zip` archive. The earlier run `run_20260905T140909Z` is a separate comparator.

- The [hash and disposition manifest](run_20260905T141606Z/ARTIFACT-MANIFEST.csv) accounts for all 54 originals. The data directory includes 24 byte-identical artifacts and nine host-metadata redactions. Raw step logs, the generated executable and two old presentation drafts remain in the local archive.
- The [core checks](run_20260905T141606Z/core_checks.csv) record 18 passing behaviors and a separate LiDAR unit-contract detection. The [safety model](run_20260905T141606Z/control_safety_checks.csv) records ten passing cases. These are host evidence.
- The [core timing batches](run_20260905T141606Z/core_microbenchmarks.csv), [Neuro-PID trials](run_20260905T141606Z/neuro_pid_trials.csv), [offload frames](run_20260905T141606Z/offload_frames.csv) and [stress ticks](run_20260905T141606Z/stress_ticks.csv) preserve the archived measurements. Parser P95 and P99 describe three batch averages. The offload test used a SHA-256 surrogate and application-layer impairments. It provides no physical GPU or DDS latency measurements.
- The [run manifest](run_20260905T141606Z/run_manifest.json) retains command shape, return codes and environment characteristics. It substitutes placeholders for the host name and local paths. The final thesis supplies the approved interpretation of the archived report and figures.

The original-layout reproduction bundle and [build instructions](../docs/BUILD_AND_REPRODUCE.md) describe how to run the historical tools. Keep new outputs separate from the historical dataset.
