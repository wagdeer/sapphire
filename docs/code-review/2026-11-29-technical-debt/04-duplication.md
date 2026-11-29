Mode: Technical Debt Audit
Scope: src/sapphire 的 frontend、common、backend、system。按行为核对重复的转换、校验、位姿组合、体素、时间分类和轨迹写出。
Baseline: 当前工作树。`git rev-parse HEAD` 为 `4440a52cb1ff93105fb203162e7f80e276c889bb`。`git status --short` 不干净，只有 `docs/designs/method-b-only-migration.md` 被修改。该文件不是本次约束来源，没有把它当成架构约束，也没有改动它。
本类查过的文件：
- 公开头：`include/sapphire/system/pipeline.hpp`，`include/sapphire/frontend/{registration,ieskf,imu_init,localmap}.hpp`（`localmap.hpp` 核对了体素插入和 `KNNHeap` 的实例化，没有逐行重审搜索展开），`include/sapphire/backend/{submap,voxelmap,pose_graph,archive}.hpp`，`include/sapphire/common/{types,config,cloud_ingest,voxel_filter,tum,utils}.hpp`。
- 实现：`src/system/pipeline.cpp`（构造、`pushLidar`、`pushImu`、`imuPose`、关键帧提交），`src/common/config.cpp`（字段表、`requireFiniteNonnegative`、`requireFinitePositive`、`validateConfig`、`requireFreshMapDirectory`），`src/common/cloud_ingest.hpp`（`IngestConfig`、`parseTimeUnit`、`parseTimeRef`、选择表、`classifyTime`、`LidarTimeSession::commit`），`src/common/voxel_filter.cpp`（`preprocessLidar`、`deterministicVoxelDownsample` 的格子下标），`src/common/tum.cpp`（`writeTumTrajectory`、`saveMapTrajectory`），`src/frontend/registration.cpp`（`VoxelSampler`、`toIsometry`、`initializeFilter`、`calc_plane_coeff`、`updateRevisit`），`src/frontend/ieskf.cpp`（`FilterRotation::Exp`、`RightJacobianSO3`、`SetInitialConditions`），`src/backend/pose_graph.cpp`（`Impl` 构造、`processFrames`、`drain`、`processSubmaps`），`src/backend/submap.cpp`（`pack`、`update`、`seal`、`evaluate`、`sealWindow`、`updateLocalPlanes`），`src/backend/voxelmap.cpp`（`Moments`、`PointCluster`、`addLidarFactors`、`evaluate_only_residual`、`adjustInertial`、`bundleRotationExp`），`src/backend/archive.cpp`（构造、`publishRevisit` 的矩合并）。
查过的测试/调用点：
- 符号：`IngestConfig`、`makeLidarTimeSession`、`timeUnitChoices`、`timeRefChoices`、`timeFieldChoices`、`parseTimeUnit`、`parseTimeRef`、`classifyTime`、`PointCluster`、`Moments::add`、`Moments::fit`、`PointCluster::cov`、`requireFreshMapDirectory`、`validateConfig`、`voxel_capacity`、`max_range_m`、`map_range_m`、`max_frames`、`writeTumTrajectory`、`saveMapTrajectory`、`deterministicVoxelDownsample`、`VoxelSampler`、`bundleRotationExp`、`FilterRotation::Exp`、`imuPose`、`toIsometry`、`give_evaluate`、`give_evaluate_g`、`adjustInertial`。
- `makeLidarTimeSession` 的库内调用只在 `include/sapphire/common/config.hpp` 的定义和 `tests/config_test.cpp`。`Submap::update` 的布尔结果只被 `PoseGraphBackend::Impl::SubmapState::processFrames` 使用；`seal` 还被 `drain` 使用，`processSubmaps` 在退出循环后调用 `drain`。`validateConfig` 的库内调用只在 `loadConfig`。`requireFreshMapDirectory` 的库内调用在 `OdometryPipeline` 构造函数和 `Archive::Impl` 构造函数。`give_evaluate_g` 只有定义，没有调用。
- 测试源码：读了 `tests/config_test.cpp` 的时间字段拷贝和默认值断言，`tests/cloud_ingest_test.cpp` 的单位词表循环，`tests/map_directory_test.cpp` 的空目录和非空目录断言。用搜索看了 `tests/{pipeline_finalization,pose_graph_finalization,registration,voxel_filter,voxelmap_io,tum,pipeline_imu_boundary}_test.cpp`。只读，未执行。
覆盖限制：
- 没有读 `external/`、`website/`、`.site-dist/`、`benchmarks/`、`docs/benchmarks/`、`docs/designs/`、`docs/robust-frontend/`、`tools/`、`scripts/`、`skill/`、`.github/`、`licenses/`、`README.zh.md`。`cfg/` 没有逐行读。`cmake/sapphireConfig.cmake.in` 和 `CMakeLists.txt` 没有按本类打开。`include/sapphire/common/ring_buffer.hpp` 没有读。
- `docs/eskf_on_gal3.md` 和 `docs/occupancy_grid.md` 不存在。因此没有把 `FilterRotation::Exp` 和 `bundleRotationExp` 的小角阈值，或 `RightJacobianSO3` 和 `rightJacobian`，判成必须相同的公式。
- 既有 `docs/code-review/` 报告没有当作证据。同目录 01、02、03 只用来避免重复收录，结论都在当前代码里重判。
- 测试只读源码，未执行。没有测试引用 `max_frames`、`Submap::seal` 或 `adjustInertial`。没有测试用容量 1、负的 `max_range_m` 或 0 的 `map_range_m` 构造 `OdometryPipeline` 或 `PoseGraphBackend`。
- 与 02 交叉：`methodB` 数值谓词的根因在本类。与 03 交叉：`pending_.size() == max_frames + 1` 的根因在本类。03 已收录的 `only_residual` 和 `KNNHeap` 不在这里重复。
- 核对后不收录：`IngestConfig` 与 `Config::Sensor::Lidar` 的五个字段、默认值和单位字符串目前相同，`makeLidarTimeSession` 逐项覆盖运行时配置。`PointCluster` 与 `Moments` 的未加权矩公式相同，平面门的点数和特征值比并不共享一份契约。`odometry.voxel_size`、滚动地图的 0.5 m、`methodB.max_range_m`、`methodB.map_range_m`、`pgo.map_voxel_size` 按 DESIGN 就是不同的量。
结果计数：确定缺陷 0，维护风险 3，待核实 0

## 维护风险

### B-RISK-001 · 满窗子图的重叠帧写了两份判断

- ID: B-RISK-001
- Severity: Medium
- Category: duplication
- File/Line: src/sapphire/src/backend/submap.cpp:43, src/sapphire/src/backend/submap.cpp:298-311, src/sapphire/src/backend/submap.cpp:443-444, src/sapphire/src/backend/submap.cpp:480, src/sapphire/src/backend/submap.cpp:536-541, src/sapphire/src/backend/pose_graph.cpp:129-137, src/sapphire/src/backend/pose_graph.cpp:146-148, src/sapphire/src/backend/pose_graph.cpp:308-312
- Origin: not applicable
- Evidence: `max_frames` 是 20，定义一次。映射线程在 `processFrames` 里对每一帧调用 `Submap::update`；返回真才立刻 `seal`。`finish` 让线程停下后，`processSubmaps` 调用 `drain`，`drain` 再调用一次 `seal`。`update` 在追加之后返回 `pending_.size() == max_frames + 1`。`seal` 用同一比较得到 `has_next`，为真时 `sealWindow(max_frames, false)`，否则 `sealWindow(pending_.size(), true)`。`evaluate` 在 `final` 为假时多取 `count + 1` 帧做 BA。`sealWindow` 只把下标 `[0, count)` 写入当前子图；非最终块再把 `poses[count]` 和 `nav[count]` 写进 `pending_.back()`，`reset` 只留下这一帧。因此当前满窗时，下标 `0 .. max_frames-1` 进入当前子图，下标 `max_frames` 的最新帧留下作为下一块的第一帧。`update` 里另有 `pending_.size() > max_frames` 的抛出，它挡的是已经攒到 `max_frames + 1` 却还没封存时再追加；这不是第三份相等比较。`frameKey` 用 `submap * max_frames + frame` 编键，也不是这道满窗条件。
- Trigger: 下一次只改两处 `== max_frames + 1` 中的一处。只把 `seal` 的比较改成与 `max_frames + 1` 不相等，同时留下 `update` 的返回条件。或者只把 `update` 的返回改成 `pending_.size() == max_frames`，同时留下 `seal` 的比较。
- Impact: 只改 `seal` 时，`update` 仍在大小变成 `max_frames + 1` 后要求封存。`seal` 把 `has_next` 当成假，于是 `count` 等于当时的 `pending_.size()`，`final` 为真。多收的是下标 `max_frames` 的那一帧，也就是刚使窗口变成 `max_frames + 1` 的最新帧。它被写进当前子图的 `local`，随后 `clear` 丢掉 `pending`，下一块不再以它开头。只改 `update` 时，第 `max_frames` 帧追加后就封存，此时第 `max_frames + 1` 帧还没有进入 `pending`。`seal` 看到大小不是 `max_frames + 1`，按最终块封存已有的 `max_frames` 帧并清空。少收的是当前代码会在下一次追加后留下的那一帧：它进不了上一块的 BA，也不是上一块留下的第一帧；再到来时 `pending` 已空，`update` 用 `build` 把它当成新子图的第一帧。两种改法都会让本应继续的块走 `final` 分支。测试没有断言 20 帧封存和 1 帧重叠。
- Recommendation: 满窗和“最新帧属于下一块”只留一处判断，`update` 的返回值和 `seal` 的 `has_next` 都走它。保持现在的 20 帧窗口：满时封存前 20 帧，留下最后一帧。
- Confidence: High

### B-RISK-002 · methodB 数值拒绝在加载和构造各写一遍

- ID: B-RISK-002
- Severity: Medium
- Category: duplication
- File/Line: src/sapphire/src/common/config.cpp:235-244, src/sapphire/src/common/config.cpp:365-372, src/sapphire/src/common/config.cpp:450-457, src/sapphire/src/common/config.cpp:512-524, src/sapphire/src/backend/pose_graph.cpp:230-235, src/sapphire/src/system/pipeline.cpp:204-206, src/sapphire/src/backend/archive.cpp:92-94
- Origin: not applicable
- Evidence: `loadConfig` 在字段表之后调用 `validateConfig`。容量先按 `IntRule::Positive` 拒绝小于等于 0，再由 `voxel_capacity < 2` 拒绝 1，两条都抛出带字段名的 `std::invalid_argument`。`max_range_m` 走 `requireFiniteNonnegative`，拒绝非有限或小于 0，0 通过。`map_range_m` 走 `requireFinitePositive`，拒绝非有限或小于等于 0。`PoseGraphBackend::Impl` 构造函数用另一段条件重复这三件事：`voxel_capacity < 2`，`max_range_m` 非有限或小于 0，`map_range_m` 非有限或小于等于 0。失败时统一抛出 `std::invalid_argument("invalid methodB configuration")`。构造函数不调用 `validateConfig`。按接受与拒绝划分，两边现在相同：容量大于等于 2，`max_range_m` 有限且大于等于 0，`map_range_m` 有限且大于 0。`OdometryPipeline` 构造函数和 `Archive::Impl` 构造函数调用的是同一个 `requireFreshMapDirectory`。空目录在这个函数里抛出“methodB map directory is empty”；已存在且非空则抛出运行时错误。这是一次实现被调用两次。`PoseGraphBackend::Impl` 的条件里还有 `map_directory.empty()`，但 `OdometryPipeline` 会先调用 `requireFreshMapDirectory`；直接构造后端时，去掉构造函数里的空检查之后仍会进入 `Archive` 的同一次检查。只改空目录这一边不会改成接受。`map_directory` 不在 `validateConfig` 里。通过构造之后，`preprocessLidar` 用 `max_range_m > 0` 决定是否截断，`Submap` 用 `map_range_m * map_range_m` 做封存范围。
- Trigger: 下一次只把构造函数里的 `max_range_m < 0` 收紧成小于等于 0，留下 `validateConfig` 的非负规则。或者只把 `validateConfig` 的 `voxel_capacity < 2` 收紧成小于 4，留下构造函数的 `< 2`。反过来只收紧构造函数的容量、或只把 `validateConfig` 的 `map_range_m` 放宽到允许 0，也是同一类分叉。
- Impact: 只收紧构造函数的 `max_range_m` 时，`loadConfig` 仍接受 0。DESIGN 写明 0 表示关闭前端截断，默认配置也是 0。`OdometryPipeline` 和 `PoseGraphBackend` 改为抛出“invalid methodB configuration”，默认 profile 无法启动。只收紧 `validateConfig` 的容量下限时，TOML 里的 2 或 3 被加载拒绝，而代码里直接填好的 `Config` 仍能构造，滚动地图按这个容量建立。只放宽 `map_range_m` 的加载规则而留下构造函数时，TOML 里的 0 能加载，构造仍抛出同一句“invalid methodB configuration”，调用方看不到是哪一个字段。`config_test` 只检查加载后的数值。`map_directory_test` 只覆盖目录，并且空目录先命中 `requireFreshMapDirectory`。
- Recommendation: 容量、`max_range_m` 和 `map_range_m` 的接受条件只留一套，加载和构造都走它。空目录和已存在且非空的目录继续只走 `requireFreshMapDirectory`。保持现在的接受集：容量至少为 2，`max_range_m` 有限且可以为 0，`map_range_m` 有限且大于 0。
- Confidence: High

### B-RISK-003 · 子图 BA 的协方差写了两份

- ID: B-RISK-003
- Severity: Low
- Category: duplication
- File/Line: src/sapphire/src/backend/voxelmap.cpp:415-418, src/sapphire/src/backend/voxelmap.cpp:822-841, src/sapphire/src/backend/voxelmap.cpp:925-955, src/sapphire/src/backend/voxelmap.cpp:1002, src/sapphire/src/backend/voxelmap.cpp:1031, src/sapphire/src/backend/voxelmap.cpp:1097-1111, src/sapphire/src/backend/voxelmap.cpp:1158-1167, src/sapphire/src/backend/voxelmap.cpp:1182
- Origin: not applicable
- Evidence: `addLidarFactors` 把每个体素里的点按帧累加成 `PointCluster`，位姿变换后相加。`total.N < 10` 的体素跳过。通过后用 `total.cov()` 做特征分解，分解失败则跳过，再用 `values[1] < .012`、`values[0] > .12 * values[1]` 或 `values[0] > .007` 跳过。留下的特征值和簇交给 `push_voxel`。`PointCluster::cov` 是 `P / N - (v / N)(v / N)^T`，每个点权重为 1，输入是米。`adjustInertial` 的 `cost_first` 调用 `only_residual(..., false)`，激光项来自这些已经存下的 `eig_values`。`damping_iter` 每次迭代先 `divide_thread`，再调用 `only_residual`；该调用使用默认 `update_voxels = true`，于是进入 `evaluate_only_residual`。那里用同一批固定簇和各帧矩重新组成簇，但不调用 `cov`，协方差写成 `sig.P / sig.N - vBar * vBar.transpose()`，`vBar = sig.v / sig.N`，并覆盖 `eig_values`。因此第一次 Hessian 仍读入选时的特征值，覆盖发生在这次试步代价里。试步被接受后，下一次 Hessian 读新缓存。最后一次试步若被拒绝，返回前再调用 `only_residual`，把缓存刷回已接受状态。边界证书随后的 `divide_thread` 读的就是这份缓存。当前两份都是未加权的 `P / N - μμ^T`。`N < 10` 的体素到不了刷新路径。缓存契约本身在 `03-naming-and-control-flow.md`，这里不重复。
- Trigger: 下一次只把 `PointCluster::cov` 的除数从 `N` 改成 `N - 1`，或改成先减均值再累加，同时留下 `evaluate_only_residual` 里的 `P / N - μμ^T`。只改内联表达式、留下 `cov`，方向相反，分叉相同。
- Impact: 平面入选用一份二次型，试步残差用另一份。`cost_first` 和第一次 Hessian 仍跟入选时存下的特征值。接受步之后的 Hessian，以及 `damping_iter` 返回后的边界证书，跟刷新后的特征值。同一次 BA 里，入选条件和试步残差不再来自同一个二次型。没有测试调用 `adjustInertial`。
- Recommendation: 子图 BA 的平面入选和特征值刷新使用同一个协方差表达式。保持现在的未加权 `P / N - μμ^T`。
- Confidence: High
