# Reproducing experiments

The repository contains the frozen-release 300-second B14 benchmark, two distinct historical policy comparisons, and a screened demo. Each comparison used paired configurations and shared observation, navigation and termination settings across its three policies. Policy order was rotated. Each trial started with a fresh simulator and belief. Absent controls are reported separately. The archived scores describe the historical code that produced them. Current release code includes later recovery and opportunistic-confirmation changes.

| Evidence | Scope | Source |
|---|---|---|
| Frozen release, Environment B14 | 60 trials, all 20 original paired scenarios, 48 attempts and 300 s. Fixed 9/20, Nearest 1/20, NBV 12/20 | [Protocol and exact commands](benchmarks/b14-frozen-300s/PROTOCOL.md), [Report](benchmarks/b14-frozen-300s/REPORT.md), [CSV](benchmarks/b14-frozen-300s/results.csv) |
| Phase 5, Environment A | 36 target-present trials, 12 configurations, 7 attempts, 75 s. Fixed 2/12, nearest 7/12, NBV 8/12. Six absent controls without false confirmation | [Raw summary](phase5/benchmark.csv), [paired outcomes](phase5/paired.csv), audit (private archive: `phase5/benchmark-audit.json`), configuration (private archive: `phase5/freeze.json`) |
| Phase 5.6–5.7, Environment B14 | 12 out of 60 primary trials, a predeclared subset of four configurations spanning clutter levels 0–3. Fixed 1/4, nearest 0/4, NBV 1/4. Common 16 attempts and 130 s | [Report](phase56/REPORT.md), [manifest](phase56/heldout/manifest.json), [per-run CSV](phase56/heldout/results.csv), [raw per-run evidence](phase56/heldout/) |
| Screened B14 demo | Randomized target 477 and persistent clutter 280, level 3. An RViz run confirmed after a real LiDAR replan and zero non-floor contacts | [Run and logs](autonomous-demo/REPORT.md) |

For the complete frozen-release benchmark, use its [reproduction commands](benchmarks/b14-frozen-300s/PROTOCOL.md). For a fresh reproduction of the **historical protocols**, use the install overlay and software-rendering settings from the README. Choose fresh output directories. These commands execute the equivalent scenario designs with the code in this checkout:

```bash
python3 src/perception_sim/test/run_phase5.py benchmark /tmp/repro-phase5 --domain 90 --headless
python3 src/perception_sim/test/run_phase56.py /tmp/repro-b14-subset \
  --suite heldout --mode policies --replicates 1 \
  --weight 0.0008 --budget 16 --seconds 130 --domain 118
```

Add `--manifest-only` to the second command to preview the evaluator-side configuration without running trials. The unexecuted Phase 5.8 [formal manifest](phase58/formal-manifest.json) describes a separate future evaluation. Historical source hashes can differ from this release. Compare the manifests, launch defaults and source revision before treating a rerun as an exact replication.

**Definitions.** Success means terminal target confirmation. Search elapsed time uses the simulation clock; wall runtime includes launch and evaluator overhead. Actual travel is the sum of native Gazebo XY sample steps from first decision through terminal time; dashboard distance instead uses ROS localization. Observation attempts include the initial adjudicated view. For recovery analysis count native non-floor contact pairs and use `path_replanned` for completed same-goal replacements. A navigation failure followed by a different goal is counted separately. Repeated frames do not count as independent searches. Time and distance distributions for confirmed runs are conditional on success. Policy-specific failure and censoring make those distributions unsuitable as overall efficiency estimates.
