# Release preparation

Repository name `lidar-guided-active-object-search`. Source snapshot derived from workspace HEAD `235884ec403ef5de7a002dab505d2fe39699e43f` plus the complete working source tree at freeze. A private local backup preserves the original documents, experimental files, Git bundle and status, and binary worktree patch. The public candidate starts with a clean snapshot. It carries no original Git author history or workspace credentials.

## Changes in the candidate

- `README.md` describes the architecture, deployment, verified demo, experimental results and constraints.
- `docs/INSTALL.md`, `docs/TECHNICAL_GUIDE.md` and `docs/EXPERIMENTS.md` document installation, the technical review and benchmark protocols.
- `THIRD_PARTY_NOTICES.md` links upstream asset terms and provenance. The owner’s source license remains undecided.
- `.gitignore` excludes build/install outputs, caches, private environment settings and transient results.
- `src/perception_sim/package.xml` declares pytest, Pillow, protobuf and Gazebo vendor bindings used by developer or evaluation entry points. Production node, navigation, search and perception logic are unchanged.
- `docs/verification/` contains staged build and test evidence, environment versions, and the size inventory. `PROJECT_CONTEXT.md` and selected historical results retain experimental provenance. Host-specific paths were replaced with placeholders in published copies, and links to files kept only in the private archive are labeled accordingly.

## Final frozen B14 results

The release includes the full 60-trial 300 s comparison, its original and frozen manifests, the exact original runner and portable reproduction wrapper, CSV and JSONL, paired CSV, analysis, and PNG/SVG figures. Bayesian NBV confirmed 12/20 (60%), Fixed Route 9/20 (45%), and Nearest Viewpoint 1/20 (5%). The paired NBV–Fixed test gave p = 0.25. All 60 native Gazebo contact audits recorded zero non-floor rover contacts. [Final report](docs/benchmarks/b14-frozen-300s/REPORT.md) · [Reproduction](docs/benchmarks/b14-frozen-300s/PROTOCOL.md)

## Evidence scope

Both ROS packages, all launch and test code, YAML/PGM maps, SDF worlds and required mesh/texture assets are included. The compact presentation ZIP contains the final benchmark bundle. The separate raw-evidence ZIP contains native audit and trial logs. No required simulation assets are omitted. Archived experimental evidence includes manifests, policy result tables, the target isolation audit, representative raw diagnostics, and successful autonomous demonstration logs. Bulk scratch logs, duplicate rendered frames, private backups and generated overlays remain outside the public snapshot.

## Review findings and release risks

1. **Metric interpretation.** The legacy `replans_after_navigation_failure` field in `phase4c_metrics.summarize` counts failures followed by another goal. Count `path_replanned` in the navigation event stream for valid same-goal replans. The dashboard uses accumulated localization, while published benchmark travel uses native simulator XY samples. Keep these measurements separate.
2. **Timing and collision envelope.** The stop and reroute tests support safety for their recorded geometry. The controller allows one successful in-motion replan per goal. Planar sensing leaves blind zones and delayed/misaligned returns can affect obstacle coverage. The demo has nonidentical recovery paths across replays.
3. **Visibility and localization.** The 2.4 m likelihood cutoff is a modeling choice. Some detections extend beyond it, and some geometrically clear views fail. Localization is local to its pose prior and can reject heavily occluded scans.
4. **Experimental scope.** The 12-run B14 subset predates some release features. The 60-run frozen comparison is the 300 s release protocol. The separate Phase 5.8 360 s manifest remains unexecuted. Historical raw and summary files retain failures and versions. The selected demo has no role in policy comparison.
5. **Isolation scope.** The source review and recorded counterfactuals support isolation for the audited residential configuration. Evaluation artifacts contain target coordinates by design and belong outside the operational decision inputs. The prior maps reveal the fixed structure, which is an explicit assumption.
6. **Publication.** The edited video and source license are owner decisions. Creating a remote and pushing are pending approval. Asset terms are preserved separately.

No corrective production algorithm change was justified by this review. The earlier dependency metadata change predates the freeze. Final integration changes are limited to documentation, reproducibility tools, and evidence.
