# Sapphire Method B-Only Migration

- **Author:** wagdeer
- **Status:** Draft; Segments 1–6 are committed where a repository owns them. See Completion status. Full ATE is not run.
- **Date:** 2026-11-27
- **Target executor:** Cursor

---

## Overview

The original frontend is gone. `OdometryPipeline` always calls the existing
`Pipeline2`, and `methodB.enabled` is no longer read as a switch. The root
profiles and the shutdown contract are committed. Partial replay has run.
`eval/` is not a Git repository. Full ATE has not run. See Completion
status.

This document defines the target data chain, the code that should remain, the
code and files that should be removed, the configuration migration, the ROS
lifecycle changes, the evaluation changes, and the exact environment Cursor
must reproduce.

The implementation should preserve current Method B algorithm behavior. This
is a consolidation task, not an algorithm-tuning task.

## The Problem

Segment 1 deleted the original frontend (GICP/VGICP registration, the
synchronous keyframe submap, and the ESKF or geometric observer). Method B
remains: point-to-plane registration over a rolling voxel map, `iEskf`,
asynchronous submap BA, submap archive retrieval, and inertial mapping
frames. Its `Submap` still owns a separate `gtsam::ISAM2`. Deleting the
original pose-graph solver does not remove GTSAM. `submap.cpp` still uses
`small_gicp::KdTree`, and `voxel_filter.cpp` still uses
`small_gicp::quick_sort_omp`.

The original pose graph is gone. `pose_graph.cpp` keeps the Method B
`SubmapState` path and is 359 lines. Shutdown calls `finishMapping()` before
the TUM write. Root profiles describe only the keys Method B still reads, and
`cfg/cfg_b` is deleted. The loader still ignores leftover original-frontend
keys, including ESKF and `[pgo.occupancy]`, and still rejects other unknown
keys. The occupancy grid stays removed.

The target is one pipeline, one configuration schema, one shutdown contract,
and one evaluation path.

## Goals

The only frontend, the public class name, removal of the `methodB.enabled`
switch, deletion of the old frontend sources, profile cleanup, shutdown, and
the partial replay path are done. See Completion status. Full ATE is not run.
Class, file, `Config::MethodB`, `[methodB]`, and `finishMapping()` names stay
as they are. Renaming them is not this plan. `Pipeline2` stays that name.
`exp09_cupola` is still divergent and is not part of these segments. The four
`spdlog::should_log` call sites are still an uncommitted working-tree edit
and are not part of these segments.

- Make the current Method B implementation the only frontend.
- Keep `sapphire::OdometryPipeline` as the public core entry point.
- Remove the runtime `methodB.enabled` switch and all original-path code.
- Remove original-path configuration keys, profiles, tests, documentation, and
  benchmark entry points.
- Make map-directory ownership explicit and prevent stale directory reuse.
- Make final trajectory and map finalization part of the pipeline shutdown
  contract.
- Update ROS 1 and ROS 2 wrappers to use one identical contract.
- Update ATE replay scripts so every replay receives a unique map directory.
- Retain historical benchmark evidence without treating it as current code.
- Provide reproducible build and test commands for both Noetic and Humble.

## Non-Goals

- Do not tune the frontend, BA, revisit logic, voxel sizes, or loop thresholds.
- Do not change frames, extrinsics, timestamp semantics, or point-time rules.
- Do not change the ATE evaluators or ground-truth preparation.
- Do not copy datasets into the workspace or container writable layer.
- Do not rewrite historical audit reports outside the active documentation.
- Do not preserve source or configuration compatibility with the old path.
- Do not add deprecated aliases, fallback implementations, or dual-mode flags.
- Do not rename classes, files, configuration struct names, TOML section
  names, or function names. Names can be discussed later. That is not a step
  of this plan.
- Do not run the full dataset suite before the partial suite and build matrix
  pass.

## Execution Segments

One implementation agent takes one segment. Do not continue into the next
segment in the same context. The next segment starts a new agent.

These segments are the implementation boundary. The phases under Detailed
Implementation Order restate the same work for a reader. They are not a
session, and they are not permission to keep going. Names do not change in
any segment: classes, files, `Config::MethodB`, `[methodB]`, and
`finishMapping()` / `PoseGraphBackend::finish()` stay as they are. Do not
add `finalizeMapping()`, `Config::Mapping`, or `[mapping]`.

Phase 0 is a precondition, not a segment. Segments 1–6 are already
committed. The uncommitted spdlog edit is not a reason to redo Segment 1.

### Completion status

This list is the landed state. A later Phase or Decision that still tells
the reader to do one of these items is stale. Segments 1–6 are committed
in the repository that owns each change. ROS 2 has no Segment 6 commit;
its HEAD is still `dadb0e06e371bbbcdae0c51bcc6009b53a43beba`. `eval/` is
not a Git repository, so the replay-script edits are not commits.
`docs/DESIGN.md` is gitignored and is not a commit. There is no next
segment.

**Segment 1: Core frontend — done, committed.** `OdometryPipeline` always
calls the existing `Pipeline2`. The old frontend sources and the tests that
existed only for them are deleted. Class names are unchanged. `pushLidar`
takes only the point cloud. Commits: core `8c69bc6`, ROS1 `0d18a43`, ROS2
`8bee283`.

**Segment 2: Configuration loader — done, committed.** The loader keeps
only the keys Method B still reads. `methodB.map_directory` is not read from
TOML. The caller sets it before constructing `OdometryPipeline`. An empty
directory and a non-empty directory are both rejected before mapping starts.
`methodB.enabled` is no longer read as a switch. The Method B worker still
starts when `pgo.enabled` is absent. That commit left the root TOML profiles
and `cfg/cfg_b` unchanged. Old keys, including ESKF and `[pgo.occupancy]`,
are ignored and not rejected. Other unknown keys are still rejected.
Segment 6 later removed those keys from the shipped profiles and deleted
`cfg/cfg_b`. The loader still ignores them when a file contains them.
Commit: core `d7bbd0c93bc2a09bf0916dd057df115b41a0a6b3`.

**Replay `map_directory` parameter — done, committed. Not Segment 4.**
Both ROS wrappers take a caller parameter `map_directory`. ROS1
`sapphire.launch` and `hilti_2022_handheld.launch` pass it into the node.
ROS 2 `sapphire.launch.py` passes it into the node. Commits: ROS1
`b1de172756b85271cc9c7b2d8e3c496d7292f0a4`, ROS2
`0568b8bc23cb32f10d7ea4f2b7be22d066401d88`. That commit did not change
shutdown order. Segment 4 moved that call and is committed; see the Segment
4 entry below.

**Occupancy grid — removed.** Removed from the module:
`occupancy_grid.hpp`, `occupancy_grid.cpp`, `occupancy_grid_test.cpp`,
`docs/occupancy_grid.md`, the `OccupancyGrid` API, `requestOccupancyGrid`,
`latestOccupancyGrid`, and `rays` export. The point-cloud map, submaps, and
pose graph remain. After that deletion, Noetic and Humble core tests were
10/10 and both wrappers built. HILTI 2022 `exp14_basement_2` ATE RMSE was
still 0.058 m. Do not implement the grid again.

**PGO topic publishers — always created. Not Segment 4.** ROS 1 and ROS 2
no longer use `pgo.enabled` to decide whether to publish
`/sapphire/trajectory`, `/sapphire/pgo/map`, and `/sapphire/pgo/graph`.
`loadConfig` ignores `pgo.enabled`. The field defaults to false, so the
previous `if` never created those three topics. Both wrappers now always
create the publishers and a 1 Hz refresh timer. An empty trajectory and an
empty map are still not published. Changed in
`src/sapphire_ros1/src/sapphire_ros.cpp` and
`src/sapphire_ros2/src/sapphire_ros.cpp`. ROS 1 is catkin-built into
`devel_ros1`. After that change, HILTI 2022 `exp14_basement_2` had 734
poses over 73.3 s, and ATE RMSE was still 0.058 m. This is not the Segment
4 shutdown order. The same ROS commits as the `map_directory` parameter
above include this publisher change. Those commits left `finishMapping()`
at its previous call site. Segment 4 moved that call and is committed; see
the Segment 4 entry below.

**Segment 3: Mapping backend finalization — done, committed.** The
original GICP pose graph and the branches taken when `submap_state_` was
null were already gone; that deletion was not repeated. `pose_graph.cpp`
keeps `SubmapState`, worker drain, snapshots, and map export. `Submap`
still owns `gtsam::ISAM2`. `submap.cpp` still reads `Config::MethodB`.
`pgo.map_voxel_size` is still the global-map leaf. The occupancy grid stays
removed. `finishMapping()` still calls `PoseGraphBackend::finish()`.
`finish()` requests the final snapshot and global map before it sets
`stop_`. The worker drains queued frames, then `SubmapState::drain()` seals
the open submap, publishes, and services those latched requests before the
thread is joined. A successful `finish()` can be repeated. A worker
exception is rethrown on every later `finish()`, and the destructor logs
it. `tests/pose_graph_test.cpp` stays deleted. The new tests are
`tests/pose_graph_finalization_test.cpp` and
`tests/pipeline_finalization_test.cpp`. Noetic
`/tmp/sapphire-method-b-noetic` and Humble
`/tmp/sapphire-method-b-humble` each passed `ctest` 11/11, including both
finalization tests. Nothing was installed over the live prefixes. Commit:
core `d7bbd0c93bc2a09bf0916dd057df115b41a0a6b3`, together with Segment 2,
the occupancy-grid deletion, the old GICP pose-graph deletion, and
`requireFreshMapDirectory`. The `exp09_cupola` divergence below was not
changed.

**Segment 4: ROS shutdown — done, committed.** The `map_directory`
parameter above is not this segment. The PGO topic publishers above are not
this segment. That commit did not change `cfg/cfg_b`, the root profiles, or
the replay scripts. Segment 6 later folded the profiles and forwarded
`map_directory` from the two HILTI 2023 launches. Both wrappers now stop
accepting LiDAR and IMU, call
`pipeline_->finishMapping()`, and only after that call returns read the
final snapshot, map, and trajectory, publish those outputs, and write the
TUM file. `TrajectorySaveStatus::Empty` fails shutdown. The name
`finishMapping()` is unchanged. ROS 1 `catkin build sapphire_ros1` succeeded
in `sapphire_ros1_dev` (`/workspace/build_ros1`, `/workspace/devel_ros1`).
ROS 2 was configured and built in `/tmp/sapphire-ros2-method-b`;
`sapphire_ros_node` linked, and nothing was installed over the live Humble
prefix. `src/sapphire_ros2/CATKIN_IGNORE` stayed in place.
`sapphire_wrapper_contract_test` passed in both containers: the ROS 1
`sapphire.launch` and `hilti_2022_handheld.launch` files and the ROS 2
`sapphire.launch.py` file pass `map_directory`, and `saveMapTrajectory` is
after `finishMapping()` returns. Commits: core
`06f478514da39e77d926d99dafa694b7545a0de1`, ROS1
`344fa5fcd56b0071f2d48bb969ee970ee935b99c`, ROS2
`dadb0e06e371bbbcdae0c51bcc6009b53a43beba`. Four unrelated
`spdlog::should_log` edits in `submap.cpp`, `submap_arxiv.cpp`, and
`registration2.cpp` remain uncommitted and are not part of this segment.

**Segment 5: Tests and build dependencies — done, committed.** The
occupancy grid stayed removed. The five kept tests
(`ring_buffer_test.cpp`, `voxel_filter_test.cpp`,
`pipeline2_imu_boundary_test.cpp`, `registration2_test.cpp`,
`voxelmap_io_test.cpp`) already include only current headers. They do not
reference the deleted frontend (`registration`, `eskf`, `deskew`,
occupancy, or `pose_graph_test.cpp`). `voxel_filter.hpp` has no obsolete
original-path comment. The sentence about the original point index is the
downsample tie-breaker and was left in place. CMake still links Eigen,
spdlog, PCL common, GTSAM, OpenMP, small_gicp, Threads, toml++, and TBB.
GTSAM stays exported because `submap.cpp` owns `gtsam::ISAM2`. small_gicp
stays exported because `submap.cpp` uses its KdTree and point cloud, and
`voxel_filter.cpp` uses `quick_sort_omp`. LZ4 was removed from
`CMakeLists.txt` and from `cmake/sapphireConfig.cmake.in`. It had been
linked because including `small_gicp::RegistrationPCL` instantiates FLANN,
and that header calls lz4. Sapphire sources do not include
`RegistrationPCL` or FLANN. The headers that are included
(`small_gicp/ann/kdtree.hpp`, `small_gicp/points/point_cloud.hpp`,
`small_gicp/util/sort_omp.hpp`) do not. `libsmall_gicp`, `libpcl_common`,
and `libgtsam` do not reference LZ4, and the Noetic and Humble object files
had no undefined lz4 or flann symbols. `find_package(PkgConfig)` existed
only for LZ4 and was removed with it. ROS wrappers were not in this commit.
The same core commit also contains the Segment 6 profile, `config_test`,
NCLT benchmark, README, `docs/DATASET_REPLAY.md`, and this design document.
Noetic `/tmp/sapphire-method-b-noetic` and Humble
`/tmp/sapphire-method-b-humble` each passed `ctest` 12/12. Nothing was
installed over the live prefixes. Commit: core
`feb2bbe84372a8c4cd69dfa7f301d043c96e16c7`. The four unrelated
`spdlog::should_log` edits remain uncommitted and are not part of this
segment. HEAD still calls `spdlog::should_log` at those four sites. The
working tree changes each one to `spdlog::default_logger_raw()->should_log`:
two in `submap.cpp`, one in `submap_arxiv.cpp`, and one in
`registration2.cpp`.

**Segment 6: Profiles, replay, and active docs — done, committed where a
repository owns the file.** The ten root profiles now describe only the
keys Method B still reads, under `[methodB]` and `Config::MethodB`. NCLT,
HILTI 2022, and S3E Alpha took the former `cfg_b` values. Bob and Carol
keep their own extrinsics, gravity, crop box, and LiDAR time rules, and
use Alpha's Method B block (`map_range_m = 80`, local feedback on, local
BA off, gravity-aligned output). Profiles with no Method B reference use
the code defaults for `[methodB]`. Mid-360 still omits `[sensor.lidar]`,
so time classification stays automatic; `require_point_time` was not
turned on. `methodB.map_directory` is not in the profiles.
`cfg/cfg_b/nclt.toml`, `cfg/cfg_b/hilti_2022_handheld.toml`, and
`cfg/cfg_b/s3e_alpha.toml` are deleted. `tests/config_test.cpp` loads
every root profile as Method B. The loader still ignores leftover
original-frontend keys, including ESKF and `[pgo.occupancy]`, and still
rejects other unknown keys. The test locks that ignore behavior. It does
not require those leftover keys to be rejected. Noetic
`/tmp/sapphire-method-b-noetic` and Humble
`/tmp/sapphire-method-b-humble` each printed `All config tests passed`
for `sapphire_config_test`. `eval/scripts/ate_replay_one.sh` is changed
on disk. It passes a new `map_directory` for each ROS 1 run
(`$LOG_ROOT/map`) and one per S3E agent (`$LOG_ROOT/$Agent/map`). It does
not create that directory and does not delete an older run. `eval/` is
not a Git repository, so that script and `eval/README.md` are not
commits. `eval/scripts/run_ate_benchmark.sh` had no logic change in this
work; it had no log line that claimed the original frontend was running.
No script uses `cfg/cfg_b`. HILTI 2023 `hilti_2023_handheld.launch` and
`hilti_2023_robot.launch` now forward `map_directory` into
`sapphire.launch`. `benchmarks/nclt_replay.cpp` no longer takes
`main|methodB`. It sets the map directory to `<output>/submaps`.
`benchmarks/run_nclt_ab.sh` runs only `cfg/nclt.toml`. The script name is
unchanged. `benchmarks/compare_nclt.py` is deleted. `method_b.csv` and
`method_b.md` stay as history. Committed active docs: `README.md`,
`README.zh.md`, and `docs/DATASET_REPLAY.md`, plus this design document.
`docs/DESIGN.md` is gitignored. It is on disk and is not a commit.
`docs/eskf_on_gal3.md` is gone from disk and was never tracked. Names are
unchanged. `Pipeline2` stays that name. Partial ATE, not the full suite:
`ATE_RVIZ=false bash eval/scripts/run_ate_benchmark.sh partial`, run
`results/ate_runs/20261128T094524Z_partial`. Replay status `ok` except
Carol: HILTI 2022 `exp14_basement_2` 0.057580429821257835, HILTI 2023
`site1_handheld_1` 0.014555725490596052, Newer College
`06_dynamic_spinning` 0.0816014702429971, S3E `S3E_Dormitory_1` Alpha
0.4926300998328075, Bob 1.3412802740029128, Carol 0.829747898769746.
Carol's evaluator status is `warning` because the ground truth has three
gaps longer than 5 s. The Carol trajectory itself is valid. Full ATE was
not run. Commits: core `feb2bbe84372a8c4cd69dfa7f301d043c96e16c7` (with
Segment 5), ROS1 `6355cc616ca76f4233c31678e88e8258d8721627`. ROS 2 has no
Segment 6 commit. Its latest commit is still
`dadb0e06e371bbbcdae0c51bcc6009b53a43beba`.

**Known issue — `exp09_cupola` frontend odometry diverges. Not fixed.** Not
part of Segments 1–6. HILTI 2022 `exp09_cupola` has 4460 poses over 445.9 s.
Time is continuous. The endpoint is about 297 km from the start. The
ground-truth endpoint is 6.8 m from the start. Over the first 90 s, the
first four control points have ATE about 0.19 m. After that the speed
increases frame by frame and is about 1800 m/s at the end. Tracking keeps
reporting success. Loop-closure code is still on the path:
`Submap::match` / `globalMatch` → `optimizedFrames` → `mapTrajectory`. A
local loop must leave 22 m and then return inside 18 m. Place retrieval
must leave 25 m first. The bounding box before divergence is under 19 m,
so loop closure never starts, and after divergence the trajectory cannot
return. The published output is `mapTrajectory()`. Loop-closure results
are not discarded. The old GICP pose graph is no longer on this path. This
divergence is not part of Segments 1–6.

### Segment 1: Core frontend

Done and committed. `OdometryPipeline` always calls the existing `Pipeline2`.
The old frontend sources and the tests that existed only for them are
deleted. Class names are unchanged. `pushLidar` takes only the point cloud.
`Pipeline2::Impl` was not moved, and `pipeline2.hpp` / `pipeline2.cpp` stay.
Commits: core `8c69bc6`, ROS1 `0d18a43`, ROS2 `8bee283`.

This segment is closed.

### Segment 2: Configuration loader

Done and committed. See Completion status. Commit: core
`d7bbd0c93bc2a09bf0916dd057df115b41a0a6b3`. The loader keeps only the keys
Method B still reads. `methodB.map_directory` is not read from TOML. The
caller sets it before constructing `OdometryPipeline`. An empty directory
and a non-empty directory are both rejected before mapping starts.
`methodB.enabled` is no longer read as a switch. The Method B worker still
starts when `pgo.enabled` is absent. Old keys, including ESKF and
`[pgo.occupancy]`, are ignored and not rejected. Other unknown keys are
still rejected. That commit left the root profiles and `cfg/cfg_b`
unchanged. Segment 6, core `feb2bbe84372a8c4cd69dfa7f301d043c96e16c7`, later
removed those keys from the shipped profiles and deleted `cfg/cfg_b`. The
loader still ignores leftover keys. It does not reject them.
`tests/config_test.cpp` locks that ignore behavior.

This segment is closed.

### Segment 3: Mapping backend finalization

Done and committed. See Completion status. Commit: core
`d7bbd0c93bc2a09bf0916dd057df115b41a0a6b3`, together with Segment 2. The
original GICP pose graph is deleted. `pose_graph.cpp` is 359 lines and keeps
`SubmapState`, worker drain, snapshots, and map export. The occupancy grid
stays removed. `finishMapping()` still calls `PoseGraphBackend::finish()`,
and that call requests the final snapshot and global map before `stop_`.
`tests/pose_graph_test.cpp` stays deleted.
`tests/pose_graph_finalization_test.cpp` and
`tests/pipeline_finalization_test.cpp` are in the tree. Names are unchanged.
There is no `finalizeMapping()`.

This segment is closed.

### Segment 4: ROS shutdown

Done and committed. See Completion status. The caller `map_directory`
parameter is not this segment. ROS 1 `sapphire.launch` and
`hilti_2022_handheld.launch` already forward it (ROS1
`b1de172756b85271cc9c7b2d8e3c496d7292f0a4`). ROS 2 `sapphire.launch.py`
already forwards it (ROS2 `0568b8bc23cb32f10d7ea4f2b7be22d066401d88`).
Segment 6 later forwarded it from the two HILTI 2023 launches (ROS1
`6355cc616ca76f4233c31678e88e8258d8721627`).
`hilti_2022_visualization.launch` and
`hilti_2022_visualization_cam0.launch` still include `sapphire.launch`
without forwarding `map_directory`. `foxglove.launch` does not start the
node.

Both wrappers stop accepting new sensor work, call
`pipeline_->finishMapping()`, and only after that call returns read the
final snapshot, map, and trajectory and write the TUM file.
`TrajectorySaveStatus::Empty` fails shutdown. The name `finishMapping()`
is unchanged. Publishers are created without a `pgo.enabled` gate. Mid-360
still omits `[sensor.lidar]`, and `require_point_time` was not turned on.
`tests/wrapper_contract_test.cpp` is in the core tree.

Landed commits: core `06f478514da39e77d926d99dafa694b7545a0de1`, ROS1
`344fa5fcd56b0071f2d48bb969ee970ee935b99c`, ROS2
`dadb0e06e371bbbcdae0c51bcc6009b53a43beba`. Both wrappers built, and
`sapphire_wrapper_contract_test` passed in both containers. The four
`spdlog::should_log` edits remain uncommitted and are not this segment.

This segment is closed.

### Segment 5: Tests and build dependencies

Done and committed. See Completion status. Commit: core
`feb2bbe84372a8c4cd69dfa7f301d043c96e16c7`, together with the Segment 6
core files. The occupancy grid stays removed. Do not restore
`occupancy_grid.hpp`, `occupancy_grid.cpp`, `occupancy_grid_test.cpp`, or
`docs/occupancy_grid.md`.

GTSAM stays exported because `Submap::Impl` owns `gtsam::ISAM2`. small_gicp
stays exported because `submap.cpp` uses its KdTree and point cloud, and
`voxel_filter.cpp` uses `quick_sort_omp`. PCL, TBB, spdlog, toml++, Eigen,
and OpenMP stay. LZ4 is not linked and is not exported.
`find_package(PkgConfig)` was removed with it. Noetic and Humble each
passed `ctest` 12/12. The four `spdlog::should_log` edits remain
uncommitted and are not this segment.

This segment is closed.

### Segment 6: Profiles, replay, and active docs

Done and committed where a repository owns the file. See Completion
status. Core `feb2bbe84372a8c4cd69dfa7f301d043c96e16c7` and ROS1
`6355cc616ca76f4233c31678e88e8258d8721627`. ROS 2 has no Segment 6 commit;
HEAD is still `dadb0e06e371bbbcdae0c51bcc6009b53a43beba`. The occupancy
grid stays removed. Do not copy it back into a profile. `eval/` is not a
Git repository. `docs/DESIGN.md` is gitignored and is not a commit.

Files this segment was allowed to change. The landed result is in
Completion status. `eval/` edits are on disk and are not commits.
`docs/DESIGN.md` is gitignored and is not a commit.
`run_ate_benchmark.sh` had no logic change.

- the root profiles listed under Replace in place
- `src/sapphire/cfg/cfg_b/nclt.toml`,
  `src/sapphire/cfg/cfg_b/hilti_2022_handheld.toml`, and
  `src/sapphire/cfg/cfg_b/s3e_alpha.toml`, deleted after their values are
  folded into the matching root profile
- `tests/config_test.cpp`, for the root-profile assertions below
- `eval/scripts/ate_replay_one.sh`
- `eval/scripts/run_ate_benchmark.sh` had no logic change. It did not claim
  the original frontend was running
- `eval/README.md`
- `src/sapphire/benchmarks/nclt_replay.cpp`
- `src/sapphire/benchmarks/README.md`
- `src/sapphire/benchmarks/run_nclt_ab.sh`, removing the original-path run.
  Do not rename that script
- `src/sapphire/benchmarks/compare_nclt.py`, deleted
- the files listed under Documentation Changes

Leave `eval/scripts/ate_cases.py` and `eval/scripts/evaluate_ate_run.py`
unchanged unless the result contract changes. The document says they stay.
Keep `src/sapphire/benchmarks/method_b.csv` and `method_b.md` as historical
evidence. Do not use them as the current benchmark table.

`ate_replay_one.sh` passes root `cfg/*.toml` and does not reference
`cfg/cfg_b`. It passes a unique `map_directory` for ROS 1 cases and one
unique map directory per S3E agent. It does not create that directory and
does not delete an older run. The script is on disk under `eval/`, which
is not a Git repository, so the edit is not a commit.
`run_ate_benchmark.sh` had no logic change.

For a root profile that has no `cfg_b` file, keep that file's gravity,
extrinsics, crop box, and LiDAR time-field rules. Fill `[methodB]` keys and
`pgo.map_voxel_size` that the file does not already set from
the Method B code defaults in Target configuration schema. The occupancy grid has been removed from the module. Do not copy
`odometry.fusion`, `registration.*`, `odometry.eskf.*`,
`odometry.observer.*`, or `pgo.keyframe_*` forward. Those conversions are
unvalidated defaults, not a replay of a previous Method B run. The profiles
without `cfg_b` are `mid360.toml`, `graco.toml`, `newer_college.toml`, the
two HILTI 2023 files, `s3e_bob.toml`, and `s3e_carol.toml`.

Landed: `config_test` loads every root profile as Method B under the
current names. Leftover original-frontend keys, including ESKF and
`[pgo.occupancy]`, are ignored. The test locks that ignore behavior. Other
unknown keys are still rejected. The test does not require the leftover
keys to be rejected. No script uses `cfg/cfg_b`. The partial suite has a
trajectory for every partial case. The numbers are in Completion status.
Carol's evaluator status is `warning` because the ground truth has three
gaps longer than 5 s. The Carol trajectory itself is valid.

```bash
cd /home/bindeer/git/sapphire_ws
ATE_RVIZ=false bash eval/scripts/run_ate_benchmark.sh partial
```

Full ATE is not run. Do not set `ATE_ALLOW_FULL=1`. That run is not a
segment.

This segment is closed.

## Decisions

### Decision 1: Keep the public class name

Keep `sapphire::OdometryPipeline` as the public name. ROS wrappers continue
to own one `OdometryPipeline`.

Segment 1 deleted the original-path body. `OdometryPipeline` always uses the
existing `Pipeline2`. `Pipeline2::Impl` was not moved into
`OdometryPipeline`, and `pipeline2.hpp` / `pipeline2.cpp` stay. The
`methodB.enabled` switch is Segment 2: it is no longer read.

`Registration2`, `LocalMap`, `SubmapArxiv`, `Pipeline2`, and `iEskf` keep
their current names. File names stay as they are. The behavior to preserve
is the current Method B code in `registration2.cpp`, `ieskf.hpp`,
`ieskf.cpp`, `pipeline2.cpp`, and `localmap.hpp`.

### Names

Not this migration, and not a step of this plan. Classes, files,
`Config::MethodB`, `[methodB]`, and `finishMapping()` stay as they are.
Names can be discussed later. The priority is that Method B still behaves
correctly after the old frontend is deleted.

### Decision 2: Keep `[methodB]` and `Config::MethodB`

Do not replace `[methodB]` with `[mapping]`. Do not rename `Config::MethodB`.
Segment 2 kept the keys Method B still reads under their current names.
`methodB.enabled` is no longer read as a switch. Old keys, including ESKF
and `[pgo.occupancy]`, are ignored and not rejected. Other unknown keys
are still rejected. Segment 6 removed those old keys from the shipped root
profiles and deleted `cfg/cfg_b`. The loader still ignores them when a
file contains them. `tests/config_test.cpp` locks that ignore behavior.

### Decision 3: Make the map directory a runtime input

`Config::MethodB::directory` is not a sensor-profile value. The caller sets
it before constructing `OdometryPipeline`. It is not read from TOML. The
struct name stays `MethodB`.

Segment 2 rejects both an empty directory and a non-empty directory before
mapping starts.

Both ROS wrappers take a caller parameter `map_directory`. ROS 1
`sapphire.launch`, `hilti_2022_handheld.launch`,
`hilti_2023_handheld.launch`, and `hilti_2023_robot.launch` forward it.
ROS 2 `sapphire.launch.py` forwards it. Those launch edits are committed.
See Completion status. `eval/scripts/ate_replay_one.sh` passes a unique
directory per ROS 1 sequence and per S3E agent. That script is not a
commit, because `eval/` is not a Git repository.
`hilti_2022_visualization.launch` and
`hilti_2022_visualization_cam0.launch` still include `sapphire.launch`
without forwarding `map_directory`. Shutdown order is Segment 4 and is
committed. `finishMapping()` returns before the TUM write.

### Decision 4: Centralize finalization

The existing operation is `OdometryPipeline::finishMapping()`, which calls
`PoseGraphBackend::finish()`. Segment 4 committed that call in both
wrappers. They stop accepting LiDAR and IMU, call `finishMapping()`, and
only after it returns read the final snapshot, map, and trajectory and
write the TUM file. `TrajectorySaveStatus::Empty` fails shutdown.

Keep that operation's name. `finishMapping()` still calls
`PoseGraphBackend::finish()`. Do not add `finalizeMapping()`. A second,
unspecified `finalizationComplete()` predicate does not exist and is not
part of this migration.

`requestSnapshot` and `requestGlobalMap` return
without recording the request once `stop_` is set. The occupancy grid has been removed from the module, including `requestOccupancyGrid`. Finalization requests
the final snapshot and global map before
`finish()` sets `stop_`. The worker then drains queued frames, calls
`SubmapState::drain()` (`Submap::seal()`, publish, then the latched
requests), and joins. A successful return can be repeated: the worker is no
longer joinable and `finish()` returns. A worker exception is rethrown on
every later `finish()`, including the backend destructor, which logs it.

### Decision 5: Point time stays on the current classifier

Mid-360 omits `[sensor.lidar]`, so time field, unit, and reference stay
automatic. `require_point_time` was not turned on. The loader ignores
`sensor.lidar.require_point_time` and does not reject that key. Other
unknown keys are still rejected. Forcing a point-time field in the Mid-360
profile is not part of Segments 1–6.

`LidarTimeSession::commit` has no `require_point_time` switch. A scan with
`IngestResult::time.ok == false` is dropped, and the drop reason is
`Commit::drop_reason`. The core does not print it. `preprocessLidar`
separately drops individual non-finite timestamps and can return an empty
cloud, which `Pipeline2::pushLidar` ignores with no diagnostic. That is the
current classifier. It is not a profile flag that this migration turned on.

### Decision 6: Preserve algorithm constants initially

The running `iEskf` noise is the constants in `registration2.cpp`
(`kGyroNoise`, `kAccelNoise`, `kGyroBiasNoise`, `kAccelBiasNoise`,
`kIterations`, `kStopStep`). `iEskf::Options` defaults in `ieskf.hpp` are
overwritten by `Registration2::initializeFilter` and are not the Method B
values. Keep the `registration2.cpp` constants unchanged. Moving them into
configuration is a later tuning task.

Keyframe submission is also hard-coded, in `Pipeline2::Impl::shouldSubmit`
and the `registration_.matches() >= 64` check. It does not read
`pgo.keyframe_distance` or `pgo.keyframe_rotation`. The motion test uses the
IMU pose, not `T_odom_lidar`. The rolling-map voxel size is the `0.5` passed
to `LocalMap`, not `odometry.voxel_size`. `odometry.voxel_size` is only the
deskewed-scan sampler leaf. Stationary initialization inside Method B waits
for 50 IMU samples and then rigidly inserts the next four scans. It does not
read `imu.init.min_samples`, the convergence thresholds, or the timeout.

## Target Data Chain

```text
ROS PointCloud2 / Imu
        |
        v
CloudView + LidarTimeSession
  - classify time field, unit, and reference
  - drop the scan when classification fails
        |
        v
wrapper conversion, not LidarTimeSession
  - toCoreCloud / to_core_cloud adds lidar_time_offset to each point stamp
  - the IMU callback adds imu_time_offset to imu.stamp
  - Pipeline2::pushLidar ignores the separate header-stamp argument
        |
        v
OdometryPipeline::pushLidar / pushImu
        |
        v
preprocessLidar
  - drop non-finite xyz and non-finite timestamps
  - drop points inside the body crop box
  - drop points beyond methodB.max_range_m when that value is > 0
  - scan start/end are the min/max timestamps that remain
        |
        v
MeasureGroup
  - scan cloud
  - IMU samples with stamp <= scan end
  - end_imu is that last sample, or the sample interpolated at scan end
        |
        v
Registration2
  - initializeFilter: at least 50 IMU samples, gravity direction, scale,
    mean gyro as gyro bias, accel bias 0; this scan is not inserted
  - initializeMap: rigidly insert the next four scans, then StartTracking
  - track, in this order:
      deskew: iEskf::Predict, then warp points into the scan-end IMU frame
      voxel-sample the deskewed scan with odometry.voxel_size
      iEskf::UpdateObserve: fit planes inside that update
      insert the sampled scan into the rolling LocalMap
        |
        v
two different poses
  OdomFrameSample
    - T_odom_lidar = T_odom_imu * T_imu_lidar
    - v_odom from the filter velocity
    - filter time; it is the scan end when end_imu was interpolated
  InertialFrame, only when matches >= 64 and shouldSubmit
    - T_odom_imu, not T_odom_lidar
    - deskewed cloud in the scan-end IMU frame
    - velocity, gyro bias, accel bias, gravity, accel scale, IMU window
        |
        +------------------------------+
        |                              |
        v                              v
live map correction              keyframe queue
Registration2::global_from_odom    InertialFrame
times gravity alignment            |
        |                          v
        |                    PoseGraphBackend worker
        |                              |
        |                    submap seal + BA
        |                    archive + revisit verification
        |                    global/local loop factors
        |                              |
        +------------------------------+
                                       |
                                       v
                         snapshot / global map /
                         map trajectory / gravity-aligned output
```

The LiDAR callback owns frontend ordering. The mapping worker owns submap
finalization and graph work. Live `mapTrajectory()` publication stays legal
during the run. Final snapshot, map, and the TUM file are read
only after finalization has joined the worker. The occupancy grid has been removed from the module.

`global_from_odom_` changes only when revisit verification accepts. It is
not the optimized keyframe pose. `SubmapState::setCorrection` stores that
transform and, when `gravity_aligned_output` is set, left-multiplies a
gravity alignment. Public `T_map_odom()` is that product.

## Critical User Journeys

### CUJ 1: Cursor builds the only pipeline in Noetic and Humble

- **Given:** The workspace is mounted at `/workspace` in both containers.
- **When:** Cursor configures a clean build with tests enabled and builds the
  core and wrapper.
- **Then:** No original-path symbols or deleted files are referenced, and both
  compilers finish successfully.

### CUJ 2: A ROS node runs a Method B session

- **Given:** A profile supplies sensor model, crop box, extrinsics, gravity, and
  time-field rules; the launch supplies a fresh `map_directory`.
- **When:** LiDAR and IMU messages are replayed.
- **Then:** The node publishes odometry, propagated odometry, deskewed cloud,
  map trajectory, and the final map, without a runtime method selector. The occupancy grid has been removed from the module.

### CUJ 3: The node shuts down normally

- **Given:** Playback has stopped and mapping frames may still be queued.
- **When:** The node receives normal shutdown.
- **Then:** It requests final outputs, drains the mapping worker, seals the
  final submap, writes a non-empty monotonic TUM trajectory, and exits without
  reading a worker-owned object after `finish`.

### CUJ 4: Partial ATE validation

- **Given:** The existing four partial dataset cases are mounted read-only.
- **When:** The evaluator runs with `ATE_RVIZ=false`.
- **Then:** Each sequence gets an isolated map directory, all four replays
  finish with valid trajectories, and ATE results are compared with the
  historical Method B evidence.

### CUJ 5: Cursor reproduces the environment after a fresh login

- **Given:** Docker, the dataset mount, and X11 socket are available.
- **When:** Cursor follows the environment section below.
- **Then:** It can build, test, launch, replay, and inspect the same code state
  without relying on an earlier chat session.

## Target Component Boundaries

### Public core API

```text
include/sapphire/
├── config.hpp
├── types.hpp
├── io/tum.hpp
├── sensor/cloud_ingest.hpp
├── odometry/
│   ├── pipeline.hpp
│   ├── pipeline2.hpp
│   ├── registration2.hpp
│   ├── ieskf.hpp
│   ├── localmap.hpp
│   ├── imu_init.hpp
│   └── voxel_filter.hpp
├── backend/
│   ├── pose_graph.hpp
│   ├── submap.hpp
│   └── submap_arxiv.hpp
└── mapping/
    └── voxelmap.hpp
```

These are the current headers. This migration does not rename them. The occupancy grid has been removed from the module.
`imu_init.hpp` is not a Method B initializer. Keep it only if
`ImuInitializer::Result` still has to live there for `imuInitResult()`.

### Core ownership

- The current `Pipeline2::Impl` owns LiDAR preprocessing, the IMU buffer,
  `MeasureGroup` assembly, keyframe policy, and submission into the mapping
  backend. It does not run `ImuInitializer`. This migration does not fold it
  into `OdometryPipeline`.
- `Registration2` owns gravity and scale initialization, the rolling
  `LocalMap`, `iEskf`, deskew, the point-to-plane update, and map insertion.
  Do not rename that class or move that state in this migration.
- `PoseGraphBackend`'s `SubmapState` owns the inertial-frame queue, submaps,
  BA, the revisit archive, loop factors, snapshots, and global map export.
  The occupancy grid has been removed from the module. The original ISAM2 graph in the same class is the other
  path.
- ROS wrappers own message conversion, parameter parsing, publication, time
  offsets, and normal shutdown sequencing.

### Target configuration schema

Persistent sensor profile. The values below are the current code defaults,
not a file to copy onto every rig. Each root profile keeps its own gravity,
crop box, extrinsics, time-field rules, and the `cfg_b` overrides that exist
for that rig.

```toml
[imu]
gravity = 9.80665

[odometry]
voxel_size = 0.25

[odometry.crop_box]
min_x = -0.5
min_y = -0.5
min_z = -0.5
max_x = 0.5
max_y = 0.5
max_z = 0.5

[methodB]
max_range_m = 0.0
map_range_m = 30.0
voxel_capacity = 350000
local_feedback = false
local_feedback_ba = true
gravity_aligned_output = false

[pgo]
map_voxel_size = 0.8

[sensor.lidar]
time_field = "auto"
time_unit = "auto"
time_ref = "auto"
max_scan_duration = 0.5
header_tolerance = 0.5

[extrinsics.T_imu_lidar]
translation = [0.0, 0.0, 0.0]
rotation_xyzw = [0.0, 0.0, 0.0, 1.0]

[output]
trajectory_dir = "/workspace/results/..."
trajectory_file = "trajectory.tum"
```

`methodB.max_range_m` is zero to disable the frontend cutoff.
`methodB.map_range_m` is the sealed-submap range. They are not the same
number. `odometry.voxel_size` is the deskewed-scan sampler.
`pgo.map_voxel_size` is used when the worker exports the global map. The
section names stay `[methodB]` and `[pgo]`.

`[imu.init]` convergence, timeout, and `min_samples` are not read by Method B.
`[sensor.imu] accel_unit` is read by `ImuInitializer` only. Method B estimates
scale in `Registration2::initializeFilter` as `gravity / ||mean accel||`.
Do not also apply `accel_unit` on this path.

The occupancy grid has been removed from the module. `[pgo.occupancy]` is no longer a schema section. Leftover keys in shipped profiles are ignored.

Known `cfg_b` overrides that must survive conversion:

- `cfg_b/nclt.toml`: `max_range_m = 40`, `local_feedback = true`,
  `local_feedback_ba = false`, `gravity_aligned_output = true`,
  `gravity = 9.8`, `time_field = "time"`, `time_ref = "relative"`,
  `max_scan_duration = 0.2`.
- `cfg_b/s3e_alpha.toml`: `map_range_m = 80`, the same feedback and
  gravity-alignment flags as NCLT, `gravity = 9.79172227`, and the same
  time-field rules as NCLT. `s3e_bob.toml` and `s3e_carol.toml` have no
  `cfg_b` file.
- `cfg_b/hilti_2022_handheld.toml`: omits the feedback flags, so the code
  defaults above apply. Time field is `timestamp` and `time_ref` is
  `absolute`. Gravity is `9.80665`.

Runtime-only core field:

```text
Config::MethodB::directory
```

It is set by the caller after `loadConfig` and before constructing
`OdometryPipeline`. It is never read from a reusable TOML profile.

The loader ignores these groups. It does not reject them. Other unknown
keys are still rejected. Segment 6 removed them from the shipped root
profiles and deleted `cfg/cfg_b`. The loader still ignores them when a
file contains them. `tests/config_test.cpp` locks that ignore behavior:



- `methodB.enabled` only. The other `methodB.*` keys listed above stay under
  `[methodB]`
- `odometry.fusion`
- `odometry.eskf.*`
- `odometry.observer.*`
- `odometry.submap.*`
- `registration.*`
- `imu.noise.*`
- `imu.init.*` convergence, timeout, interval, and `min_samples`
- `sensor.imu.accel_unit`
- `pgo.*` except `map_voxel_size`, which stays under `pgo`. The occupancy grid has been removed from the module

`pgo.keyframe_*`, loop thresholds, and `update_period_sec` belong to the
original graph. They are not Method B inputs and are not moved.

## Core File Disposition

### Modify

| File | Change |
|---|---|
| `src/sapphire/src/system/pipeline.cpp` | Done in Segment 1. The original path is gone. `OdometryPipeline` keeps the public API and always uses the existing `Pipeline2`. `pushLidar` takes only the point cloud. `Pipeline2::Impl` was not inlined. |
| `src/sapphire/include/sapphire/system/pipeline.hpp` | Done in Segment 1. Public lifecycle/output API kept. Original-path members and the two-implementation delegation are gone. `pushLidar` takes only the point cloud. `Pipeline2` stays. |
| `src/sapphire/src/odometry/registration2.cpp` | Keep the file and the `Registration2` class. Preserve behavior. |
| `src/sapphire/include/sapphire/odometry/registration2.hpp` | Keep the file and the class name. |
| `src/sapphire/include/sapphire/frontend/localmap.hpp` | Keep the file and the `LocalMap` class. |
| `src/sapphire/include/sapphire/backend/submap_arxiv.hpp` | Keep the file and the `SubmapArxiv` class. |
| `src/sapphire/src/backend/submap_arxiv.cpp` | Keep the file and the class name. |
| `src/sapphire/include/sapphire/backend/voxelmap.hpp` | Keep the file name. Update includes only if a caller requires it. |
| `src/sapphire/src/backend/voxelmap.cpp` | Keep the file name and behavior. |
| `src/sapphire/include/sapphire/backend/pose_graph.hpp` | Done in Segment 3, core `d7bbd0c`. The original GICP graph and the `PoseGraphBackend(const Config::Pgo&)` constructor are gone. The remaining constructor is `PoseGraphBackend(const Config&)`. Snapshots, map trajectory, and the Method B calls stay. Do not rename the file. GTSAM stays with `Submap`. |
| `src/sapphire/src/backend/pose_graph.cpp` | Done in Segment 3, core `d7bbd0c`. The original GICP graph is deleted. The file is 359 lines. It keeps `SubmapState`, worker drain, snapshots, and map export. The occupancy grid stays removed. `Submap` still owns its own ISAM2; do not delete GTSAM with the original graph. `Impl::start` starts the Method B worker when `pgo.enabled` is absent (Segment 2). |
| `src/sapphire/include/sapphire/backend/submap.hpp` | Keep Method B submap API and `Config::MethodB`. Remove only original-path `Config::Pgo` assumptions that Method B does not read. Do not rename the config struct. |
| `src/sapphire/src/backend/submap.cpp` | Keep Method B submap BA/revisit logic and `Config::MethodB` access. Do not change it to another config type. |
| `src/sapphire/include/sapphire/common/types.hpp` | Remove original-path config/result structs. Keep the name `Config::MethodB`. Move `MapTrajectory` types here. |
| `src/sapphire/src/common/config.cpp` | Done in Segment 2, core `d7bbd0c`. The loader keeps the keys Method B still reads. `methodB.enabled` is not a switch. The map directory is not read from TOML. Old keys, including ESKF and `[pgo.occupancy]`, are ignored and not rejected. Other unknown keys are still rejected. That commit left the root profiles and `cfg/cfg_b` unchanged. Segment 6 later folded the profiles and deleted `cfg/cfg_b`. The ignore behavior is unchanged. |
| `src/sapphire/include/sapphire/common/config.hpp` | Segment 2 updated the loader. Names are unchanged. Empty and non-empty map directories are already rejected before mapping. Do not treat that rule as remaining work. |
| `src/sapphire/include/sapphire/common/tum.hpp` | Depend on `types.hpp` for trajectory types instead of `backend/pose_graph.hpp`. |
| `src/sapphire/src/common/tum.cpp` | Update includes only; trajectory serialization stays unchanged. |
| `src/sapphire/include/sapphire/common/voxel_filter.hpp` | Keep preprocessing/downsampling; remove obsolete comments that mention the original path only. |
| `src/sapphire/src/common/voxel_filter.cpp` | Keep behavior. |
| `src/sapphire/include/sapphire/frontend/ieskf.hpp` | Keep `iEskf` and this file unchanged. |
| `src/sapphire/src/frontend/ieskf.cpp` | Keep behavior. Do not replace it with the old frontend filter. |
| `src/sapphire/include/sapphire/frontend/imu_init.hpp` | Method B does not construct `ImuInitializer`. Keep `ImuInitializer::Result` only while `imuInitResult()` still returns that shape. `Pipeline2` fills it from the filter after `initializeFilter`. |
| `src/sapphire/src/odometry/imu_init.cpp` | Deleted in Segment 1 with the old frontend. Do not restore it. `Pipeline2` does not call it. `imu_init.hpp` stays while `imuInitResult()` still returns `ImuInitializer::Result`. |
| `src/sapphire/include/sapphire/common/cloud_ingest.hpp` | Time-session conversion stays. `LidarTimeSession::commit` has no `require_point_time` switch. Mid-360 omits `[sensor.lidar]`, so classification stays automatic. `require_point_time` was not turned on. |
| `src/sapphire/include/sapphire/common/ring_buffer.hpp` | Keep unchanged. |
| `src/sapphire/include/sapphire/mapping/occupancy_grid.hpp` | Already removed. Not a remaining change. |
| `src/sapphire/src/mapping/occupancy_grid.cpp` | Already removed. Not a remaining change. |
| `src/sapphire/include/sapphire/common/utils.hpp` | Keep the local-map search tables and matrix aliases used by Method B. |
| `src/sapphire/CMakeLists.txt` | Done. Segment 1 removed the old frontend sources and the preintegration/Lie install paths. Segment 5, core `feb2bbe`, dropped the LZ4 link and the `PkgConfig` lookup that existed only for LZ4. GTSAM and small_gicp stay. Do not rename the remaining sources. |
| `src/sapphire/cmake/sapphireConfig.cmake.in` | Done in Segment 5, core `feb2bbe`. LZ4 is not exported. GTSAM stays because `Submap::Impl` owns `gtsam::ISAM2`. small_gicp stays because `submap.cpp` uses its KdTree and point cloud, and `voxel_filter.cpp` uses `quick_sort_omp`. PCL, TBB, spdlog, toml++, Eigen, and OpenMP stay. |

### Delete with the original path

Deleted in Segment 1 with the old frontend (core `8c69bc6`). This list is not
remaining work:

- `src/sapphire/include/sapphire/frontend/registration.hpp`
- `src/sapphire/src/frontend/registration.cpp`
- `src/sapphire/include/sapphire/odometry/eskf.hpp`
- `src/sapphire/src/odometry/eskf.cpp`
- `src/sapphire/include/sapphire/odometry/observer.hpp`
- `src/sapphire/src/odometry/observer.cpp`
- `src/sapphire/include/sapphire/odometry/submap.hpp`
- `src/sapphire/src/odometry/submap.cpp`
- `src/sapphire/include/sapphire/odometry/deskew.hpp`
- `src/sapphire/src/odometry/deskew.cpp`
- `src/sapphire/include/sapphire/odometry/detail/mean_only_gal3_integrator.hpp`
- `src/sapphire/include/sapphire/testing/integrate_measurement.hpp`
- `src/sapphire/external/lie/Gal3.hpp`
- `src/sapphire/external/lie/SEn3.hpp`
- `src/sapphire/external/lie/SO3.hpp`
- `src/sapphire/external/lie/TG.hpp`
- `src/sapphire/external/preintegration/input.hpp`
- `src/sapphire/external/preintegration/params.hpp`
- `src/sapphire/external/preintegration/preintegration.hpp`
- `src/sapphire/external/preintegration/state.hpp`

Those files were deleted from Git in Segment 1.

### Keep unchanged except includes

- `src/sapphire/include/sapphire/benchmarks/nclt_input.hpp`
- `src/sapphire/external/tsl/robin_growth_policy.h` — Removed later with the Robin Hood headers. Not current repository content.
- `src/sapphire/external/tsl/robin_hash.h` — Removed later with the Robin Hood headers. Not current repository content.
- `src/sapphire/external/tsl/robin_hood.h` — Removed later with the Robin Hood headers. Not current repository content.
- `src/sapphire/external/tsl/robin_map.h` — Removed later with the Robin Hood headers. Not current repository content.
- `src/sapphire/licenses/NOTICE.md`
- `src/sapphire/licenses/lidar-frontend-GPL-3.0.txt`
- `src/sapphire/licenses/voxel-bundle-GPL-2.0.txt`

## Configuration Profile Migration

Convert every root profile to the permanent Method B schema. Do not leave
duplicate `cfg_b` variants.

### Replace in place

- `src/sapphire/cfg/graco.toml`
- `src/sapphire/cfg/hilti_2022_handheld.toml`
- `src/sapphire/cfg/hilti_2023_handheld.toml`
- `src/sapphire/cfg/hilti_2023_robot.toml`
- `src/sapphire/cfg/mid360.toml`
- `src/sapphire/cfg/nclt.toml`
- `src/sapphire/cfg/newer_college.toml`
- `src/sapphire/cfg/s3e_alpha.toml`
- `src/sapphire/cfg/s3e_bob.toml`
- `src/sapphire/cfg/s3e_carol.toml`

Each profile must retain only sensor-specific values and Method B-compatible
common values:

- `imu.gravity`, which `loadConfig` stores in `imu.init.gravity_mag`;
- `odometry.voxel_size` and the crop box;
- sensor time field, unit, reference, duration, and header tolerance;
- LiDAR-to-IMU extrinsics;
- `methodB.max_range_m`, `methodB.map_range_m`, voxel capacity, local
  feedback, `local_feedback_ba`, gravity-aligned output, and `pgo.map_voxel_size`.
  The occupancy grid has been removed from the module.
- output path fields.

Do not keep `imu.init` convergence keys, `sensor.imu.accel_unit`, or
`pgo.keyframe_*` in order to preserve Method B. Those inputs are not on this
path.

### Delete after conversion

- `src/sapphire/cfg/cfg_b/nclt.toml`
- `src/sapphire/cfg/cfg_b/hilti_2022_handheld.toml`
- `src/sapphire/cfg/cfg_b/s3e_alpha.toml`

The existing `cfg_b` values are the starting point for the matching root
profiles. For profiles without a `cfg_b` version, preserve that root file's
gravity, extrinsics, crop box, and LiDAR time-field rules. Use the Method B
code defaults for `[methodB]` keys and `pgo.map_voxel_size`
that the root file does not already set. The occupancy grid has been removed from the module. Do not copy `odometry.fusion`,
`registration.*`, `odometry.eskf.*`, `odometry.observer.*`, or `pgo.keyframe_*`
forward. There is no Method B reference profile for `mid360.toml`,
`graco.toml`, `newer_college.toml`, the two HILTI 2023 files, or
`s3e_bob.toml` / `s3e_carol.toml`. Those conversions are unvalidated defaults,
not a replay of a previous Method B run.

## ROS Wrapper Implementation

### Shared behavior

Done and committed for the shutdown contract. See Completion status.
Both wrappers take `map_directory`. ROS 1 `sapphire.launch`,
`hilti_2022_handheld.launch`, `hilti_2023_handheld.launch`, and
`hilti_2023_robot.launch` forward it. ROS 2 `sapphire.launch.py` forwards
it. `hilti_2022_visualization.launch` and
`hilti_2022_visualization_cam0.launch` still include `sapphire.launch`
without forwarding it. `finishMapping()` returns before the TUM write.
The occupancy grid stays removed. The landed contract is:



1. Load one profile.
2. Read required `map_directory`.
3. Reject a directory that already contains mapping data.
4. Assign the directory to `config.methodB.directory`.
5. Construct `OdometryPipeline`.
6. Always create trajectory/PGO publishers because mapping is mandatory.
7. During shutdown, stop accepting new sensor work.
8. Request the final snapshot and map. The occupancy grid has been removed from the module. Do this inside
   finalization, before the worker is stopped. Live timers may already have
   requested the same outputs during the run.
9. Call `pipeline_->finishMapping()`, which calls `PoseGraphBackend::finish()`.
   Both wrappers do this before they read the final outputs. Do not add
   `finalizeMapping()`.
10. Read the final snapshot, map, and trajectory after that call returns.
11. Publish final outputs where possible.
12. Write the TUM trajectory once. `TrajectorySaveStatus::Empty` fails
    shutdown.

### Maps and finalization

Keep the existing shutdown operation. Do not add a new name:

```text
void finishMapping();
```

`finishMapping()` does:

- be safe to call again after a successful return;
- request the final snapshot and global map before `stop_` is set. The occupancy grid has been removed from the module.
- let the worker drain queued inertial frames;
- seal the open submap inside that worker (`SubmapState::drain`);
- join the mapping thread;
- surface a worker exception to the caller. `finish()` rethrows that
  stored exception on every later call.

Live publishers may keep calling `mapTrajectory()` during the session. The
TUM export and any other final-output read happen after finalization
returns. Do not add `finalizationComplete()`; this document does not define
that predicate, and the current code has no such function.

### ROS 1 files

The shutdown commit is ROS1 `344fa5fcd56b0071f2d48bb969ee970ee935b99c`.
The HILTI 2023 `map_directory` forward is ROS1
`6355cc616ca76f4233c31678e88e8258d8721627`.
`hilti_2022_visualization.launch` and
`hilti_2022_visualization_cam0.launch` still do not forward
`map_directory`. `foxglove.launch` does not start the node.

Listed scope:

- `src/sapphire_ros1/src/sapphire_ros.cpp`
- `src/sapphire_ros1/include/sapphire_ros1/sapphire_ros.hpp`
- `src/sapphire_ros1/README.md`
- `src/sapphire_ros1/docs/INTERFACE_CONTRACT.md`
- `src/sapphire_ros1/docs/DOCKER.md`
- `src/sapphire_ros1/docs/HILTI_REPRODUCTION.md`
- `src/sapphire_ros1/launch/sapphire.launch`
- `src/sapphire_ros1/launch/hilti_2022_handheld.launch`
- `src/sapphire_ros1/launch/hilti_2022_visualization.launch`
- `src/sapphire_ros1/launch/hilti_2022_visualization_cam0.launch`
- `src/sapphire_ros1/launch/hilti_2023_handheld.launch`
- `src/sapphire_ros1/launch/hilti_2023_robot.launch`
- `src/sapphire_ros1/launch/foxglove.launch`

Left in place. `src/sapphire_ros1/docs/MIGRATION.md` is the ROS 1 package
note. It is not part of the Segment 4 or Segment 6 commits.

### ROS 2 files

The shutdown commit is ROS2 `dadb0e06e371bbbcdae0c51bcc6009b53a43beba`.
There is no later ROS 2 commit. `sapphire.launch.py` already forwards
`map_directory`.

Listed scope:

- `src/sapphire_ros2/src/sapphire_ros.cpp`
- `src/sapphire_ros2/include/sapphire_ros2/sapphire_ros.hpp`
- `src/sapphire_ros2/README.md`
- `src/sapphire_ros2/docs/INTERFACE_CONTRACT.md`
- `src/sapphire_ros2/launch/sapphire.launch.py`

Historical review files under `src/sapphire_ros2/docs/code-review/` may remain
as history but must not be treated as current interface documentation.

### Wrapper parameter

```text
map_directory  required string
```

Both wrappers take this parameter. ROS 1 `sapphire.launch`,
`hilti_2022_handheld.launch`, `hilti_2023_handheld.launch`, and
`hilti_2023_robot.launch` forward it. ROS 2 `sapphire.launch.py` forwards
it. Those edits are committed. See Completion status.
`hilti_2022_visualization.launch` and
`hilti_2022_visualization_cam0.launch` still do not forward it.
`eval/scripts/ate_replay_one.sh` passes a unique directory per ROS 1 run
and per S3E agent. That script is not a commit, because `eval/` is not a
Git repository. Shutdown order is Segment 4 and is committed.

### Wrapper behavior to remove

- `config.pgo.enabled` no longer gates the trajectory and map publishers.
- Profile paths no longer use `cfg/cfg_b`.
- The original frontend is gone, so there is one output path.
- Optional no-point-time behavior was not turned into a mandatory point
  timestamp. Mid-360 omits `[sensor.lidar]`, time classification stays
  automatic, and `require_point_time` was not turned on. The loader ignores
  `sensor.lidar.require_point_time`.

## Evaluation and Benchmark Changes

### `eval/scripts/ate_replay_one.sh`

Changed on disk. `eval/` is not a Git repository, so this edit is not a
commit. `run_ate_benchmark.sh` had no logic change.

- The script passes root `cfg/*.toml`. It does not reference `cfg/cfg_b`.
  Those profiles are Method B profiles after Segment 6.
- It passes a unique `map_directory` for ROS 1 cases (`$LOG_ROOT/map`).
- It passes one unique map directory per S3E agent (`$LOG_ROOT/$Agent/map`).
- It passes the directory through launch and direct-node commands.
- It does not create that directory and does not delete an older run.

```text
$LOG_ROOT/map
$LOG_ROOT/$Agent/map
```

### `eval/scripts/run_ate_benchmark.sh`

Sequence selection and ATE evaluation are unchanged. This work did not
change the script. It had no log line that claimed the original frontend
was running.

### `eval/scripts/ate_cases.py`

Keep unchanged unless the result contract changes.

### `eval/scripts/evaluate_ate_run.py`

Keep unchanged. The output TUM format and evaluator inputs do not change.

### `eval/README.md`

Updated on disk. `eval/` is not a Git repository, so this edit is not a
commit. The file documents a fresh `map_directory` for every replay, the
single Method B pipeline, the no-copy dataset rule, and `ATE_RVIZ=false`
for automated runs.

### NCLT benchmark

Done in core `feb2bbe84372a8c4cd69dfa7f301d043c96e16c7`:

- `src/sapphire/benchmarks/nclt_replay.cpp` no longer takes `main|methodB`.
  It sets the map directory to `<output>/submaps`.
- `src/sapphire/benchmarks/README.md` describes a single replay.
- `src/sapphire/benchmarks/run_nclt_ab.sh` runs only `cfg/nclt.toml`. The
  script name is unchanged.
- `src/sapphire/benchmarks/compare_nclt.py` is deleted.

Keep as historical evidence:

- `src/sapphire/benchmarks/method_b.csv`
- `src/sapphire/benchmarks/method_b.md`

Do not use those files as the current benchmark table. A full-suite Method
B-only baseline is not generated. Full ATE is not run.

## Test Migration

### Keep with their current names

- `tests/pipeline2_imu_boundary_test.cpp`
- `tests/registration2_test.cpp`
- `tests/voxelmap_io_test.cpp`

Update includes and config inside them only where the schema or deleted
headers require it. Do not rename the test files.

### Keep with include/config updates

- `tests/cloud_ingest_test.cpp`
- `tests/config_test.cpp`
- `tests/ring_buffer_test.cpp`
- `tests/tum_test.cpp`
- `tests/voxel_filter_test.cpp`

`tests/occupancy_grid_test.cpp` is already removed with the occupancy grid.

`tests/config_test.cpp` was updated in Segment 6, core `feb2bbe`. It
proves:

- every shipped root profile loads as Method B;
- leftover original-frontend keys, including ESKF and `[pgo.occupancy]`,
  are ignored. The test locks that ignore behavior. It does not require
  those keys to be rejected. Other unknown keys are still rejected;
- `Config::MethodB::directory` is not accepted from TOML;
- Mid-360 omits `[sensor.lidar]`, so time classification stays automatic.
  `require_point_time` is not turned on. The loader ignores that key;
- extrinsics, gravity, crop box, and time fields remain valid per rig.

### Delete with removed implementation

Deleted in Segment 1 with the old frontend. Not remaining work:

- `tests/eskf_test.cpp`
- `tests/gal3_eskf_test.cpp`
- `tests/observer_test.cpp`
- `tests/registration_test.cpp`
- `tests/submap_test.cpp`
- `tests/pipeline_test.cpp`
- `tests/deskew_test.cpp`
- `tests/mean_only_gal3_integrator_test.cpp`
- `tests/gal3_independent_test.cpp`
- `tests/preintegration_test.cpp`

Deleted in Segment 3, core `d7bbd0c`. Not remaining work:

- `tests/pose_graph_test.cpp`

### Create

Done. These files are in the tree:

- `tests/pose_graph_finalization_test.cpp`, covering the remaining
  `PoseGraphBackend` / `SubmapState` path. Segment 3, core `d7bbd0c`.
- `tests/pipeline_finalization_test.cpp`. Segment 3, core `d7bbd0c`.
- `tests/map_directory_test.cpp`. Segment 2 rejects an empty directory and
  a non-empty directory before mapping. Do not treat that rule as remaining
  work.
- `tests/wrapper_contract_test.cpp`. Segment 4, core `06f4785`.

Required assertions, now covered by those tests and by `config_test` where
noted:

- two pipelines cannot use the same map directory. Segment 2 rejects both
  an empty directory and a non-empty directory before mapping, including a
  non-empty directory that does not contain `blocks/` or `places/`. The
  occupancy grid is already removed, so `rays/` is not a mapping output;
- finalization requests outputs before `stop_`, drains queued frames, and
  seals the final submap;
- live `mapTrajectory()` remains available during the run;
- the TUM file is written only after finalization, and an empty file fails;
- a successful `finishMapping()` can be repeated without deadlocking or
  throwing;
- a worker exception still reaches the caller;
- map trajectory written to TUM is monotonic and non-empty;
- wrapper launch parameters include `map_directory`. ROS 1
  `sapphire.launch`, `hilti_2022_handheld.launch`, and the two HILTI 2023
  launches forward it. ROS 2 `sapphire.launch.py` forwards it.
  `hilti_2022_visualization.launch` and
  `hilti_2022_visualization_cam0.launch` still do not;
- shipped profiles load. Leftover keys, including ESKF and
  `[pgo.occupancy]`, are ignored. Other unknown keys are rejected. Segment
  6 removed the leftover keys from the shipped profiles. The loader still
  ignores them when a file contains them.

## Documentation Changes

Committed in core `feb2bbe84372a8c4cd69dfa7f301d043c96e16c7`:

- `src/sapphire/README.md`
- `src/sapphire/README.zh.md`
- `src/sapphire/docs/DATASET_REPLAY.md`
- `src/sapphire/docs/designs/method-b-only-migration.md`

Not a commit:

- `src/sapphire/docs/DESIGN.md` is gitignored. It is on disk and is not in
  the Segment 6 commit.
- `eval/README.md` is updated on disk. `eval/` is not a Git repository.

Gone from disk, and never tracked:

- `src/sapphire/docs/eskf_on_gal3.md`

The occupancy grid has been removed from the module, including `src/sapphire/docs/occupancy_grid.md`.

Historical audit and benchmark files may remain if clearly labeled historical.
Do not mix historical report cleanup into the source migration commit.

## Detailed Implementation Order

Follow Execution Segments when deciding what one implementation agent may
change. The phases below restate the same work in reading order. They are
not permission to continue from one phase into the next in the same context.

### Phase 0: Freeze the starting point

Historical precondition. The migration commits are already on `main`. The
spdlog patch in step 2 was not committed and is not part of Segments 1–6.

1. The recorded starting core commit was `6cb3d11`.
2. Not done. Four `spdlog::should_log` call sites are still uncommitted.
   HEAD still has `spdlog::should_log` in `submap.cpp` (two sites),
   `submap_arxiv.cpp` (one site), and `registration2.cpp` (one site). The
   working tree changes each call to
   `spdlog::default_logger_raw()->should_log`.
3. The recorded wrapper starting commits were ROS 1 `56dee52` and ROS 2
   `aaf8c33`. Later wrapper commits are in Completion status.
4. The landed commits are on `main`. Do not open `feat/method-b-only` for
   work that is already committed.
5. The commit messages record the change. Do not repeat this phase.

### Phase 1: Change the core API and schema

Steps 1–7 landed in Segments 1–3. Do not repeat them. `Impl::start`
starts the Method B worker when `pgo.enabled` is absent.

1. Done in Segment 1. The original-path implementation is gone from
   `pipeline.cpp` and `pipeline.hpp`. `OdometryPipeline` always uses the
   existing `Pipeline2`. `Pipeline2::Impl` was not moved into `pipeline.cpp`.
2. Done in Segment 2. `methodB.enabled` is no longer read as a switch.
3. Done. `Config::MethodB` and `[methodB]` stay. There is no
   `Config::Mapping` or `[mapping]`. Renaming them is not this plan.
   `Pipeline2` stays that name.
4. Done in Segment 2. The caller sets the map directory before constructing
   `OdometryPipeline`. It is not read from TOML.
5. Done in Segment 2. The parser keeps the Method B keys. Old keys, including
   ESKF and `[pgo.occupancy]`, are ignored and not rejected. Other unknown
   keys are still rejected. Segment 6 removed those keys from the shipped
   root profiles. The loader still ignores them when a file contains them.
   `tests/config_test.cpp` locks that ignore behavior.
6. Done in Segment 1. `pushLidar` takes only the point cloud. The wrapper
   still adds `lidar_time_offset` inside `toCoreCloud` / `to_core_cloud`, and
   `imu_time_offset` on the IMU stamp. Those offsets were not moved into
   `LidarTimeSession`.
7. Done in Segment 3, core `d7bbd0c`. `finishMapping()` /
   `PoseGraphBackend::finish()` requests the final snapshot and global map
   before `stop_`. There is no `finalizeMapping()`.

Do not rename classes, files, `Config::MethodB`, `[methodB]`, or
`finishMapping()`. `Registration2`, `LocalMap`, `SubmapArxiv`, `Pipeline2`,
and `iEskf` keep their current names.

Gate passed in Segment 1. The old frontend files are already deleted.

### Phase 2: Delete original-path implementation

Done in Segment 1, core commit `8c69bc6`. The steps below are that deletion,
not remaining work. `tests/pose_graph_test.cpp` is not part of it.

1. Removed includes of the old frontend headers: `eskf.hpp`, `observer.hpp`,
   `registration.hpp`, `odometry/submap.hpp`, and `deskew.hpp`.
2. Deleted the files listed in the deletion section. `pipeline2.hpp`,
   `pipeline2.cpp`, `registration2.*`, `ieskf.*`, `localmap.hpp`, and
   `submap_arxiv.*` stay.
3. Deleted the tests that existed only for that frontend, and their CMake
   targets.
4. Removed the old external preintegration and Lie include/install paths.
   Those headers are deleted from Git. See the deletion list.
5. Done in Segment 5, core `feb2bbe`. LZ4 is not linked and is not exported.
   GTSAM and small_gicp stay exported. Their Method B callers are listed in
   the CMake disposition row. Do not remove them with the old frontend.

Segment 1 is committed (core `8c69bc6`). Do not repeat this phase.

### Phase 3: Collapse the mapping backend

Done in Segment 3, core `d7bbd0c`. The occupancy grid stays removed. The
original GICP pose graph is deleted. `pose_graph.cpp` is 359 lines.
`finishMapping()` requests outputs before `stop_`.

1. Removed the original `PoseGraphBackend::Impl` branches.
2. Kept the `SubmapState` backend.
3. Snapshot, map, and trajectory output no longer depend on the original
   graph. The occupancy grid stays removed.
4. `finishMapping()` / `PoseGraphBackend::finish()` requests outputs before
   stopping. There is no `finalizeMapping()`.
5. Added `tests/pose_graph_finalization_test.cpp` and
   `tests/pipeline_finalization_test.cpp`. `tests/pose_graph_test.cpp` stays
   deleted. Empty and non-empty map-directory rejection is Segment 2.

Gate passed: the finalization tests ran in the Noetic and Humble `ctest`
results recorded in Completion status.

### Phase 4: Convert profiles and wrappers

The profile conversion and the shutdown-order commits are landed. See
Completion status. `hilti_2022_visualization.launch` and
`hilti_2022_visualization_cam0.launch` still include `sapphire.launch`
without forwarding `map_directory`.

1. Done in Segment 6, core `feb2bbe`. Root profiles describe Method B keys.
   `[methodB]` and `Config::MethodB` stay.
2. Done in Segment 6, core `feb2bbe`. `cfg/cfg_b` is deleted.
3. `map_directory` is on both wrappers. ROS 1 `sapphire.launch`,
   `hilti_2022_handheld.launch`, and the two HILTI 2023 launches forward
   it. ROS 2 `sapphire.launch.py` forwards it. The two HILTI 2022
   visualization launches do not.
4. Done. Wrappers no longer use `pgo.enabled` to create the trajectory and
   map publishers. The loader still ignores `pgo.enabled`.
5. The launch files named in step 3 and both `INTERFACE_CONTRACT.md` files
   are in the commits in Completion status. The two visualization launches
   are not updated.
6. Core `README.md` and `README.zh.md` are in core `feb2bbe`.
   `docs/DESIGN.md` is gitignored and is not a commit.
7. Done in Segment 4. `finishMapping()` returns before the TUM write.

Gate passed for the builds and `sapphire_wrapper_contract_test` recorded in
Completion status. The two visualization launches are the exception in
step 3.

### Phase 5: Update replay and benchmark automation

The core benchmark files are committed in `feb2bbe`. The `eval/` script
edits are on disk and are not commits, because `eval/` is not a Git
repository. `run_ate_benchmark.sh` had no logic change.

1. `eval/scripts/ate_replay_one.sh` passes a new `map_directory` for each
   ROS 1 run (`$LOG_ROOT/map`) and one per S3E agent
   (`$LOG_ROOT/$Agent/map`). It does not create that directory and does not
   delete an older run. That edit is not in a Git repository.
2. Done in core `feb2bbe`. `benchmarks/nclt_replay.cpp` no longer takes
   `main|methodB`. `benchmarks/run_nclt_ab.sh` runs only `cfg/nclt.toml`.
   `benchmarks/compare_nclt.py` is deleted. The script name is unchanged.
3. `method_b.csv` and `method_b.md` stay as history.
4. Partial ATE was run. See Completion status for
   `results/ate_runs/20261128T094524Z_partial`.
5. Carol's evaluator status is `warning` because the ground truth has three
   gaps longer than 5 s. The trajectory itself is valid. The other partial
   cases are `ok`.

Gate: the partial suite has a trajectory for every partial case. Full ATE
is not this phase.

### Phase 6: Documentation and full validation

Core `README.md`, `README.zh.md`, `docs/DATASET_REPLAY.md`, and this design
document are in core `feb2bbe`. `docs/occupancy_grid.md` is already removed.
`docs/DESIGN.md` is gitignored and is not a commit. `docs/eskf_on_gal3.md`
is gone from disk and was never tracked. `eval/README.md` is updated on
disk and is not a commit. Full ATE is not run and is not an implementation
segment.

1. The committed core docs above are updated. `docs/DESIGN.md` and
   `eval/README.md` are not commits.
2. Recorded in Completion status: Noetic and Humble core `ctest` was 12/12
   after Segment 5, and both wrappers built in Segment 4.
3. Core tests and `sapphire_wrapper_contract_test` passed, as recorded in
   Completion status.
4. Partial ATE ran. See Completion status.
5. Full ATE is not run. It is not an implementation segment.
6. A new full-suite Method B-only benchmark summary is not generated.
7. A full-suite comparison against the historical Method B evidence is not
   done. `exp09_cupola` is a known frontend divergence and is not one of
   these steps.

## Cursor Environment Reproduction

### Required workspace layout

```text
/home/bindeer/git/sapphire_ws
├── src/sapphire
├── src/sapphire_ros1
├── src/sapphire_ros2
├── eval
├── results
├── docker-compose.yml
└── docker-compose.ros1.yml
```

The workspace root itself is not a valid Git repository. Treat the three
`src/sapphire*` directories as separate repositories.

### Required host resources

- Docker with both existing images:
  - `sapphire:noetic-foxglove`
  - `sapphire:humble`
- Evaluation image:
  - `sapphire-slam-eval:nightly_2026_11_06`
- Dataset mount:
  - `/mnt/e/dataset`
- X11 socket for optional RViz:
  - `/tmp/.X11-unix`
- `DISPLAY`, normally `:0`

### Start or verify containers

From the workspace root:

```bash
docker compose -f docker-compose.ros1.yml up -d
docker compose -f docker-compose.yml up -d
docker ps --format 'table {{.Names}}\t{{.Status}}\t{{.Image}}'
```

Expected names:

```text
sapphire_ros1_dev
sapphire_ros_dev
```

Verify mounts:

```bash
docker inspect sapphire_ros1_dev \
  --format '{{range .Mounts}}{{.Source}} -> {{.Destination}} rw={{.RW}}{{println}}{{end}}'

docker inspect sapphire_ros_dev \
  --format '{{range .Mounts}}{{.Source}} -> {{.Destination}} rw={{.RW}}{{println}}{{end}}'
```

### Confirm repository state

```bash
git -C src/sapphire status --short --branch
git -C src/sapphire_ros1 status --short --branch
git -C src/sapphire_ros2 status --short --branch
```

Do not treat an unrelated dirty tree as a new migration segment. Segments
1–6 are committed where a repository owns the change. See Completion
status. Four `spdlog::should_log` call sites are still uncommitted and are
not part of those segments. HEAD still has `spdlog::should_log` in:

```text
src/backend/submap.cpp
src/backend/submap_arxiv.cpp
src/odometry/registration2.cpp
```

`submap.cpp` has two call sites. The other two files have one each. The
working tree changes every call to `spdlog::default_logger_raw()->should_log`.
Do not commit that diff as part of Segments 1–6. `docs/designs/` is this
document.

### Clean core build: Noetic

```bash
docker exec sapphire_ros1_dev bash -lc '
set +u
source /opt/ros/noetic/setup.bash
set -e
cmake -S /workspace/src/sapphire \
  -B /tmp/sapphire-method-b-noetic \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON \
  -DSAPPHIRE_BUILD_BENCHMARKS=ON
cmake --build /tmp/sapphire-method-b-noetic -j2
cd /tmp/sapphire-method-b-noetic
ctest --output-on-failure -j2
'
```

### Clean core build: Humble

```bash
docker exec sapphire_ros_dev bash -lc '
set +u
source /opt/ros/humble/setup.bash
set -e
cmake -S /workspace/src/sapphire \
  -B /tmp/sapphire-method-b-humble \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON \
  -DSAPPHIRE_BUILD_BENCHMARKS=ON
cmake --build /tmp/sapphire-method-b-humble -j2
cd /tmp/sapphire-method-b-humble
ctest --output-on-failure -j2
'
```

### ROS 1 wrapper build

```bash
docker exec sapphire_ros1_dev bash -lc '
set +u
source /opt/ros/noetic/setup.bash
set -e
cmake -S /workspace/src/sapphire_ros1 \
  -B /tmp/sapphire-ros1-method-b \
  -DCMAKE_BUILD_TYPE=Release \
  -DCATKIN_ENABLE_TESTING=ON
cmake --build /tmp/sapphire-ros1-method-b -j2
'
```

### ROS 2 wrapper build

```bash
docker exec sapphire_ros_dev bash -lc '
set +u
source /opt/ros/humble/setup.bash
set -e
cmake -S /workspace/src/sapphire_ros2 \
  -B /tmp/sapphire-ros2-method-b \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON
cmake --build /tmp/sapphire-ros2-method-b -j2
'
```

For the workspace eval runner, rebuild the canonical spaces:

```bash
docker exec sapphire_ros1_dev bash -lc '
cd /workspace
source /opt/ros/noetic/setup.bash
catkin build sapphire_ros1
'
```

ROS 2 currently has a `CATKIN_IGNORE` marker so the ROS 1 catkin workspace does
not include it. For a canonical ROS 2 install, temporarily move that marker,
run colcon, and restore it:

```bash
docker exec sapphire_ros_dev bash -lc '
set -e
marker=/workspace/src/sapphire_ros2/CATKIN_IGNORE
backup=/tmp/sapphire_ros2.CATKIN_IGNORE
if [[ -f "$marker" ]]; then mv "$marker" "$backup"; fi
trap "if [[ -f \"$backup\" ]]; then mv \"$backup\" \"$marker\"; fi" EXIT
source /opt/ros/humble/setup.bash
cd /workspace
colcon build \
  --packages-select sapphire_ros2 \
  --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
'
```

### Automated replay smoke test

Run without RViz first:

```bash
cd /home/bindeer/git/sapphire_ws
ATE_RVIZ=false bash eval/scripts/run_ate_benchmark.sh partial
```

The runner must never copy datasets. It reads from `/datasets` inside the
containers.

### Full replay after partial passes

```bash
cd /home/bindeer/git/sapphire_ws
ATE_ALLOW_FULL=1 ATE_RVIZ=false bash eval/scripts/run_ate_benchmark.sh full
```

Do not set `ATE_ALLOW_FULL=1` until both build matrices and the partial suite
pass.

## Verification Plan

### Static checks

```bash
rg -n 'methodB\.enabled|odometry/eskf\.hpp|odometry/observer\.hpp|odometry/registration\.hpp|SubmapManager' \
  src/sapphire/include src/sapphire/src src/sapphire/tests src/sapphire/cfg

rg -n 'cfg/cfg_b|pgo\.enabled|odometry\.fusion|registration\.type' \
  src/sapphire src/sapphire_ros1 src/sapphire_ros2 eval

rg -n 'spdlog::should_log' src/sapphire
```

Expected:

- no build or runtime references to the removed old-frontend headers;
- `Pipeline2`, `Registration2`, `LocalMap`, `SubmapArxiv`, and `iEskf` remain;
- no profile path using `cfg_b`;
- committed `HEAD` still has four `spdlog::should_log` calls, listed under
  Confirm repository state. The working-tree replacement is not a commit
  and is not part of Segments 1–6;
- historical docs may still contain old names, but active code must not.

### Build matrix

- Noetic core: configure, build, CTest.
- Humble core: configure, build, CTest.
- Noetic ROS 1 wrapper: configure, build, conversion test.
- Humble ROS 2 wrapper: configure, build, conversion test.

### Behavioral tests

- pipeline initialization and IMU boundary behavior;
- point-to-plane registration;
- map-directory reuse rejection;
- finalization drains pending frames;
- final trajectory is non-empty and monotonic;
- repeated finalization is safe;
- all shipped profiles load;
- leftover original-frontend keys, including ESKF and `[pgo.occupancy]`, are
  ignored. `tests/config_test.cpp` locks that ignore behavior;
- other unknown keys are rejected.

### Dataset validation

1. Partial suite with RViz disabled. Done. See
   `results/ate_runs/20261128T094524Z_partial` in Completion status.
2. Every partial case has a trajectory. Carol's evaluator status is
   `warning` because the ground truth has three gaps longer than 5 s. The
   trajectory itself is valid.
3. The partial run is the evidence above. `exp09_cupola` was not in that
   partial set. Its frontend divergence is still unfixed and is not part of
   Segments 1–6.
4. Full suite is not run. It is not an implementation segment.
5. A full-suite comparison with the historical Method B benchmark is not
   done.
6. Treat threshold changes as investigation triggers, not automatic code
   defects.

## Rollback

Use one branch per repository and do not mix algorithm changes with the
migration.

If the migration fails:

- revert the core migration branch to the starting commit;
- revert wrapper branches to their recorded starting commits;
- keep generated evaluation artifacts outside source control;
- preserve historical Method B benchmark files;
- do not force-push or rewrite shared main history.

## Alternatives Considered

### Alternative A: Keep both implementations behind `methodB.enabled`

- **Pros:** No immediate migration risk; old behavior remains available.
- **Cons:** Keeps duplicate configuration, tests, shutdown semantics, and
  confusing API types.
- **Reason for rejection:** Rejected by author requirement: the project will
  not maintain compatibility with the original branch.

### Alternative B: Keep `OdometryPipeline` facade and delete only unreachable code

- **Pros:** Smaller immediate diff.
- **Cons:** Leaves the original path in the tree and hides which shutdown
  rules still apply.
- **Reason for rejection:** The original path is deleted in this migration.
  `Pipeline2` stays as its own class. This migration does not rename it. It
  is the only frontend behind `OdometryPipeline`.

### Alternative C: Rename all classes and files in one large rewrite

- **Pros:** Clean final naming.
- **Cons:** Large mechanical diff obscures the deletion and makes rollback
  harder.
- **Reason for rejection:** Not this migration. Names stay as they are. The
  priority is that Method B still works after the old frontend is deleted.

## Acceptance Checklist

- [x] One runtime pipeline exists. `OdometryPipeline` always calls the existing `Pipeline2` (Segment 1, core `8c69bc6`).
- [x] `methodB.enabled` is no longer read as a switch (Segment 2, core `d7bbd0c`).
- [x] Class names, file names, `Config::MethodB`, `[methodB]`, and
      `finishMapping()` are unchanged. Renaming them is not this plan.
      `Pipeline2` stays that name.
- [x] Old ESKF/Observer/GICP/SubmapManager code is deleted (Segment 1).
- [x] Old preintegration and Lie headers are deleted from Git with the old
      frontend (Segment 1, core `8c69bc6`). See the deletion list.
      `tests/preintegration_test.cpp` is deleted with them. This is not
      remaining work.
- [x] Shipped root profiles use the Method B schema. `cfg/cfg_b` is deleted
      (Segment 6, core `feb2bbe`). The loader still ignores leftover keys,
      including ESKF and `[pgo.occupancy]`. `config_test` locks that ignore
      behavior. Other unknown keys are still rejected.
- [x] Map directory is a required runtime input and cannot be reused.
      Core rejects an empty or non-empty directory (Segment 2, core
      `d7bbd0c`). ROS 1 `sapphire.launch` and `hilti_2022_handheld.launch`
      forward it (`b1de172`). The two HILTI 2023 launches forward it
      (`6355cc6`). ROS 2 `sapphire.launch.py` forwards it (`0568b8b`).
      `eval/scripts/ate_replay_one.sh` passes a fresh directory per ROS 1
      run and per S3E agent. `eval/` is not a Git repository, so that script
      edit is not a commit. `hilti_2022_visualization.launch` and
      `hilti_2022_visualization_cam0.launch` still do not forward
      `map_directory`.
- [x] Mid-360 time classification stays automatic. `[sensor.lidar]` is
      omitted and `require_point_time` is not turned on. The loader ignores
      `sensor.lidar.require_point_time`. Point timestamps were not made a
      forced profile flag.
- [x] `finishMapping()` requests outputs before `stop_`, drains the worker,
      and seals the final submap (Segment 3, core `d7bbd0c`).
- [x] No wrapper writes the TUM file before finalization (Segment 4, core
      `06f4785`, ROS1 `344fa5f`, ROS2 `dadb0e0`). Live trajectory publication
      still calls `mapTrajectory()` during the run.
- [x] No eval script uses `cfg/cfg_b`. `eval/scripts/ate_replay_one.sh` and
      `eval/README.md` are changed on disk and are not commits, because
      `eval/` is not a Git repository. `run_ate_benchmark.sh` had no logic
      change.
- [x] Noetic core, Noetic wrapper, Humble core, and Humble wrapper builds
      are recorded in Completion status. After Segment 5, both core builds
      passed `ctest` 12/12.
- [x] Core tests pass in both containers. Segment 3 recorded 11/11,
      including both finalization tests. Segment 5 recorded 12/12. Both
      wrappers built.
- [x] `sapphire_wrapper_contract_test` passed in both containers (Segment 4).
- [x] Partial ATE has a trajectory for every partial case, run
      `results/ate_runs/20261128T094524Z_partial`: HILTI 2022
      `exp14_basement_2` 0.057580429821257835, HILTI 2023
      `site1_handheld_1` 0.014555725490596052, Newer College
      `06_dynamic_spinning` 0.0816014702429971, S3E Dormitory Alpha
      0.4926300998328075, Bob 1.3412802740029128, Carol 0.829747898769746.
      Carol's evaluator status is `warning` because the ground truth has
      three gaps longer than 5 s. The Carol trajectory itself is valid.
- [ ] Full ATE is not run. It is not an implementation segment.
- [x] Committed active docs describe the permanent pipeline: `README.md`,
      `README.zh.md`, and `docs/DATASET_REPLAY.md` (core `feb2bbe`).
      `docs/eskf_on_gal3.md` is gone from disk and was never tracked.
- [ ] `docs/DESIGN.md` is gitignored and is not a commit. `eval/README.md`
      is updated on disk. `eval/` is not a Git repository, so that edit is
      not a commit. The four `spdlog::should_log` sites listed in Completion
      status are still uncommitted and are not part of Segments 1–6.
      `exp09_cupola` frontend odometry still diverges and is not part of
      these segments.

*Drafted with EGM*
