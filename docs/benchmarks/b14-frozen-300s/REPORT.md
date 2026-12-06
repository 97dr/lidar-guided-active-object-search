# Frozen release B14 benchmark

All 60 registered policy trials are included. The earlier 130-second comparison is separate.
See [frozen manifest](manifest.json), [protocol](PROTOCOL.md), [trial CSV](results.csv), the accompanying raw evidence archive, and [paired outcomes](analysis/paired-scenarios.csv).

## Confirmation

| Policy | Confirmed | Fraction | 95% Wilson interval |
| --- | ---: | ---: | ---: |
| Fixed Route | 9/20 | 45% | 25.8%–65.8% |
| Nearest Viewpoint | 1/20 | 5% | 0.9%–23.6% |
| Bayesian NBV | 12/20 | 60% | 38.7%–78.1% |

| Clutter level | Fixed | Nearest | NBV |
| --- | ---: | ---: | ---: |
| 0 | 3/5 | 0/5 | 4/5 |
| 1 | 2/5 | 1/5 | 3/5 |
| 2 | 2/5 | 0/5 | 3/5 |
| 3 | 2/5 | 0/5 | 2/5 |

| Simulation seconds | Fixed | Nearest | NBV |
| --- | ---: | ---: | ---: |
| 60 | 1/20 | 0/20 | 5/20 |
| 120 | 4/20 | 0/20 | 6/20 |
| 180 | 8/20 | 0/20 | 9/20 |
| 240 | 8/20 | 1/20 | 10/20 |
| 300 | 9/20 | 1/20 | 12/20 |

## Effort and execution

| Policy | Elapsed, all (s) | Travel, all (m) | Confirmation time, successes (s) | Travel, successes (m) | Decision latency (ms) | RTF | Contact runs / audited |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Fixed Route | 300.13 (n=20) | 26.92 (n=20) | 138.55 (n=9) | 13.63 (n=9) | 14.69 (n=20) | 1.00 (n=20) | 0/20 |
| Nearest Viewpoint | 267.28 (n=20) | 4.44 (n=20) | 238.34 (n=1) | 4.43 (n=1) | 8.81 (n=20) | 1.00 (n=20) | 0/20 |
| Bayesian NBV | 248.49 (n=20) | 21.13 (n=20) | 127.10 (n=12) | 9.88 (n=12) | 77.30 (n=20) | 1.00 (n=20) | 0/20 |

All effort entries are medians. Failed trials with low travel remain failures. Successful-only summaries can compare different scenario subsets. Decision latency is a per-decision wall-clock measurement summarized by trial median. Travel is physical position integration over simulated time.

## Paired comparison

| Comparison | First only | Second only | Both | Neither | First minus second | Paired bootstrap 95% | Exact two-sided p |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Nearest Viewpoint vs Fixed Route | 0 | 8 | 1 | 11 | -40.0% | -60.0% to -20.0% | 0.008 |
| Bayesian NBV vs Fixed Route | 3 | 0 | 9 | 8 | +15.0% | +0.0% to +30.0% | 0.250 |
| Bayesian NBV vs Nearest Viewpoint | 11 | 0 | 1 | 8 | +55.0% | +35.0% to +75.0% | 0.001 |

These paired contrasts are descriptive for 20 scenarios. Each clutter stratum contains five scenarios. Exact comparisons are unadjusted for multiplicity, and the bootstrap resamples whole scenarios. Clutter levels also differ in placement, orientation, and observability.

## Failures and observation categories

- **Fixed Route** — simulation_time_budget: 11
- **Nearest Viewpoint** — viewpoint_budget: 19
- **Bayesian NBV** — simulation_time_budget: 8

Navigation failures, valid and invalid observations, replans, viewpoint changes, contact samples, localization errors, rooms visited and observability bins remain in the CSV and [analytical summary](analysis/summary.json).

## Figures

- [Confirmation and time thresholds](analysis/success.png) · [SVG](analysis/success.svg)
- [Travel and duration](analysis/search-effort.png) · [SVG](analysis/search-effort.svg)
- [Paired outcomes](analysis/paired-outcomes.png) · [SVG](analysis/paired-outcomes.svg)
- [Decision overhead](analysis/overhead.png) · [SVG](analysis/overhead.svg)

## Interpretation and verification

The batch took 66 minutes 21 seconds of elapsed wall time with four workers. The summed individual wall times were 3.91 hours. All 60 evaluators exited successfully. The recorded source and manifest hash recheck passed after the run. Deadline terminations can be logged slightly past 300 s while cancellation settles. The cumulative confirmation table uses the exact stated thresholds.

Across the nine scenarios both NBV and Fixed confirmed, the median paired NBV-minus-Fixed differences were −97.38 simulation seconds and −8.73 m. These are conditional on joint success. Over all 20 pairs, the corresponding medians were −0.03 s and −3.21 m. NBV’s median trial decision latency was 77.30 ms versus 14.69 ms for Fixed. Median simulation real-time factors were approximately 0.998 for each policy under the four-worker load. Nearest visited exactly one non-hallway room in every trial and reached the observation cap on all 19 misses. Its 4.44 m median overall travel therefore reflects limited exploration in this protocol.

| Policy | Valid observations | Invalid observations | Failed goals | Valid same-goal replans | Obstacle-driven reselections | Median of trial median XY localization error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Fixed | 297 | 2 | 3 | 3 | 2 | 7.13 mm |
| Nearest | 949 | 2 | 0 | 0 | 0 | 5.63 mm |
| NBV | 287 | 1 | 2 | 0 | 1 | 6.78 mm |

All trials returned nonempty native contact telemetry with zero non-floor rover contacts. This result describes the audited simulated runs. For the 16 broader-observability targets the policies confirmed 9, 1, and 11, respectively. Only NBV confirmed one of the two limited-observability targets. No policy confirmed either of the two targets classified as lattice-unobservable. These geometric labels describe the sampled camera model.

NBV confirmed more targets than Nearest in this paired set. Its three additional confirmations over Fixed correspond to three discordant pairs, with exact two-sided p = 0.25. The result does not establish an overall advantage over the fixed coverage baseline. The highest-clutter group ended tied at 2/5 for NBV and Fixed. Each clutter-level comparison has only five configurations, and the level is confounded with the other scenario properties in this manifest.
