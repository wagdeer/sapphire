Mode: Technical Debt Audit
Scope: src/sapphire 的 frontend、common、backend、system 实现。只查函数名或控制流藏住的契约，以及一个函数捆住的多阶段副作用。
Baseline: 当前工作树。`git rev-parse HEAD` 为 `4440a52cb1ff93105fb203162e7f80e276c889bb`。`git status --short` 不干净，只有 `docs/designs/method-b-only-migration.md` 被修改。该文件不是本次约束来源，没有把它当成架构约束，也没有改动它。
本类查过的文件：
- 公开头：`include/sapphire/system/pipeline.hpp`，`include/sapphire/frontend/{registration,ieskf,localmap}.hpp`，`include/sapphire/backend/{submap,voxelmap,pose_graph,archive}.hpp`，`include/sapphire/common/{types,config,utils,cloud_ingest,voxel_filter}.hpp`。
- 实现：`src/system/pipeline.cpp`（`pushLidar`、`pushImu`、`propagate`、`latestResult`、`finishMapping` 的转发），`src/frontend/registration.cpp`（`process`、`initializeFilter`、`initializeMap`、`track`、`deskew`、`observe`、`insertScan`、`score`、`refine`、`updateRevisit`、`verifyRevisit`），`src/frontend/ieskf.cpp`（`SetInitialConditions`、`Predict`、`PredictTip`、`Update`、`UpdateObserve`、`StartTracking`），`src/backend/submap.cpp`（`update`、`seal`、`evaluate`、`sealWindow`、`match`、`globalMatch`、`publishRevisit`、`updateLocalPlanes`），`src/backend/voxelmap.cpp`（`addLidarFactors`、`adjustInertial`、`integrate`，以及 `VoxelBundleOptimizer` 的 `divide_thread`、`only_residual`、`damping_iter`，`VoxelLidarFactors::acc_evaluate2`、`evaluate_only_residual`），`src/backend/archive.cpp`（`indexAndQuery`、`deposit`、`correlate`、`publishRevisit`），`src/backend/pose_graph.cpp`（`addFrame`、`processFrames`、`drain`、`finish`、`setCorrection`、`mapTrajectory`），`src/common/config.cpp`（字段表、`isLegacyIgnored`、`loadSchema`），`src/common/voxel_filter.cpp`（`preprocessLidar` 与降采样前半段），`src/common/tum.cpp`（`writeTumTrajectory`），`include/sapphire/common/cloud_ingest.hpp`（`classifyTime`、`ingest`、`LidarTimeSession::commit`）。
查过的测试/调用点：
- 符号：`KNNHeap<`、`update_worst_unrolled`、`getTopK`、`getTopK_VN`、`calc_plane_coeff`、`only_residual`、`update_voxels`、`evaluate_only_residual`、`damping_iter`、`divide_thread`、`adjustInertial`、`need_converge`、`kIterations`、`gravity_mag`、`imu.gravity`、`isLegacyIgnored`、`max_frames`。
- `only_residual` 的调用在 `damping_iter` 两处和 `adjustInertial` 两处。`adjustInertial` 的调用在 `Submap::Impl::evaluate` 与 `optimizeLocalFrames`。`getTopK` 的调用在 `Registration::observe`。`getTopK_VN` 在库实现和测试里没有调用点；它在安装头里，本类不把它判成死代码。
- 测试源码：读了 `tests/pipeline_imu_boundary_test.cpp`。用搜索看了 `tests/{config,registration,pose_graph_finalization,pipeline_finalization,voxelmap_io,cloud_ingest}_test.cpp` 里与重力、封存帧数、`adjustInertial`、`KNNHeap` 有关的断言。只读，未执行。
覆盖限制：
- 没有读 `external/`、`website/`、`benchmarks/`、`docs/designs/`、`docs/robust-frontend/`、`tools/`、`scripts/`、`skill/`、`.github/`、`README.zh.md`。既有 `docs/code-review/` 报告没有当作证据。同目录的 01、02 只用来避免把已归到别类的问题再写一遍，结论都按当前代码重判。
- `docs/eskf_on_gal3.md` 和 `docs/occupancy_grid.md` 不存在。本类没有用它们核对滤波器方程或占据栅格。`Predict`、`give_evaluate`、`acc_evaluate2` 的公式因此不在本类下结论。
- `cfg/` 的 profile 没有逐行读。重力键以 `src/common/config.cpp` 的字段表和忽略规则为准。
- `cmake/` 不存在。本类不核对构建目标。
- 测试只读源码，未执行。没有测试调用 `adjustInertial`、`damping_iter` 或 `only_residual`，也没有第二个 `KNNHeap` 的 K。
- `voxelmap.cpp` 的点云文件读写、`archive.cpp` 的频谱缓存细节、`localmap.hpp` 的 `getMap` / `resetMap` 没有按本类标准逐段打开。
- 01 留给本类的 `ImuInitConfig` 不收录。加载器把 TOML `imu.gravity` 写入 `config.imu.init.gravity_mag`，`Registration` 构造函数把这个标量当作重力大小，`config_test.cpp` 断言这条映射，`[imu.init]` 被 `isLegacyIgnored` 整段忽略。这是 DESIGN 已写明的忽略。名字和键不一致没有让 `Registration` 改用别的物理量。若有人在 TOML 的 `[imu.init]` 里写值而加载失败不可观察，根因是配置契约，留给 `08-errors-and-contracts.md`。
结果计数：确定缺陷 0，维护风险 2，待核实 0

## 维护风险

### B-RISK-001 · 残差函数默认改写 BA 特征缓存

- ID: B-RISK-001
- Severity: Medium
- Category: naming and control flow
- File/Line: src/sapphire/src/backend/voxelmap.cpp:822-844, src/sapphire/src/backend/voxelmap.cpp:925-959, src/sapphire/src/backend/voxelmap.cpp:977-1031, src/sapphire/src/backend/voxelmap.cpp:1166-1182, src/sapphire/src/backend/voxelmap.cpp:1272-1276, src/sapphire/src/backend/submap.cpp:452-461
- Origin: not applicable
- Evidence: 子图封存走 `sealWindow` → `evaluate` → `adjustInertial`。`adjustInertial` 在初始位姿上调用 `damping_iter`。`damping_iter` 每次试步先把位姿增量写进 `x_stats_temp`，再调用 `update_state` 把陀螺和加速度偏置增量加进 `dbg` / `dba`，然后调用 `only_residual(x_stats_temp, voxhess, imus_factor)`。`update_state` 只保存并增加 `dbg`、`dba`，不改别的预积分量。只有 `q > 0` 才把 `x_stats_temp` 赋回 `x_stats`。该函数的第四个参数默认 `update_voxels = true`。为真时它调用 `evaluate_only_residual`，把 `eig_values`、`eig_vectors`、`pcr_adds` 写成这次调用位姿上的分解。拒绝试步时，`x_stats` 保持接受位姿，控制流只把 `dbg` / `dba` 从 `dbg_buf` / `dba_buf` 拷回，并把 `is_calc_hess` 设为 false。循环若继续，下一轮就跳过 `divide_thread`。特征缓存没有在这个分支恢复。函数末尾的注释写明：只有最后一步被拒绝时，才用接受位姿再调用一次 `only_residual` 来重建缓存。`acc_evaluate2` 直接读这三份缓存，不写它们。`adjustInertial` 在边界证书路径上、在 `damping_iter` 返回之后调用 `divide_thread`；代价没有严格下降、结果或位姿非有限、平移超过 0.5 m 或转角超过 0.15 rad，或 `boundary` 为空时，不会走到这次调用。当前顺序下，接受步的缓存与 `x_stats` 一致；最后一次试步被拒绝时，返回语句会先重建缓存，证书用的才是接受位姿。`adjustInertial` 在形变后再调用一次不带标志的 `only_residual`，同样依赖这个默认写入来得到形变后的代价。
- Trigger: 下一次让 `only_residual` 的默认值与函数名一致，把 `update_voxels` 默认改成 false；或者删掉 `damping_iter` 返回处那次重建，同时留下试探调用上的默认写入。
- Impact: 默认改成 false 后，试探代价里的激光部分来自 `cached_residual`，对应的是上一次写入缓存时的位姿，不是 `x_stats_temp`。接受或拒绝因此不再比较试探位姿的激光残差。第一次接受之后，循环内的 `divide_thread` 仍读这份旧分解，Hessian 不再对应当前接受位姿。边界证书同样读不到优化后的分解。形变后的 `only_residual` 不刷新缓存，`cost_last` 的激光项仍是形变前的特征值；1273 行拿它与 `cost_first` 比较，不再判断形变后的激光残差。只删掉返回处的重建、同时留下试探调用的默认写入时，只要退出前最后一次试步被拒绝，包括相对变化小于 1e-6 时提前 break，试探位姿的特征向量会留给后面的 `divide_thread`。边界协方差和 `interior_shift_m` 就在接受位姿上使用被拒绝的分解。`evaluate` 用 `boundary.valid` 和 `interior_shift_m` 决定这块子图是压缩进一个位姿，还是退回逐帧里程计。
- Recommendation: 每个调用点显式写出是否刷新特征缓存。拒绝试步之后，下一次分解必须对应当前接受的位姿。保持现在的接受阈值、代价比较和边界证书结果。
- Confidence: High

### B-RISK-002 · K 的满堆分支不读取模板参数

- ID: B-RISK-002
- Severity: Low
- Category: naming and control flow
- File/Line: src/sapphire/include/sapphire/frontend/localmap.hpp:45-81, src/sapphire/include/sapphire/frontend/localmap.hpp:139, src/sapphire/include/sapphire/frontend/localmap.hpp:374-377, src/sapphire/include/sapphire/frontend/registration.hpp:85, src/sapphire/src/frontend/registration.cpp:30-48, src/sapphire/src/frontend/registration.cpp:302-306, src/sapphire/src/frontend/registration.cpp:326-347
- Origin: not applicable
- Evidence: `KNNHeap<K>` 用 `count < K` 判断未满，满了之后 `try_insert` 调用 `update_worst_unrolled`。该函数只比较 `dist2_[0]` 到 `dist2_[4]`，并把最坏下标写成 0 到 4。`LocalMap<Point, Scalar>::getTopK` 在一组搜索结束后，若 `top_K.count == 5` 且 `max_dist2_ < orders_min_dis2[group_idx]`，就停止后续组。库内两处实例化都是 `KNNHeap<5, ...>`：`LocalMap` 的堆别名是 `KNNHeap<5, Point>`，`Registration` 的堆别名是 `KNNHeap<5, Eigen::Vector3f>`。`V3` 是 `Eigen::Matrix<float, 3, 1>`，两处是同一种堆。`observe` 有档案时只用档案平面，否则用中心距离不超过 15 m 的局部平面。选中的平面没有命中，或者没有选中平面时，才调用 `getTopK`。`count < 4` 则丢弃，否则把 `count` 交给 `calc_plane_coeff`。后者的参数是 `std::array<V3, 5>`，`N == 5` 时用 5 行矩阵，其余 N 用 4 行矩阵并按 `j < N` 写行。当前 K 为 5，传入拟合的 `count` 只能是 4 或 5；展开、停止条件和数组长度都按 5 个槽工作，4 点走 4 行矩阵。`std::array<V3, 5>` 会在 K 改变时让 `observe` 的调用先编译失败；`update_worst_unrolled` 和 `count == 5` 不会。
- Trigger: 下一次把两处 `KNNHeap<5, ...>` 改成同一个新的 K，并把 `calc_plane_coeff` 的 `std::array<V3, 5>` 改成该 K，使 `observe` 能通过编译，同时留下展开函数、`count == 5` 和 `if (N == 5)` 的 4 行分支。
- Impact: 堆满后的替换仍只在前五个槽里选最坏槽。K 大于 5 时，更近的点覆盖前五个槽之一，多出来的更远槽留在堆里；`getTopK` 还会在 `count == 5` 且 `max_dist2_ < orders_min_dis2[group_idx]` 时停止，调用方拿不到新的 K。若 `count` 因此大于 5，`calc_plane_coeff` 的 `else` 向 4 行矩阵写入第 5 行及以后。K 小于 5 时，满堆路径读取 `dist2_[4]`，超出数组；`count == 5` 不会成立，这段提前结束也不再触发。当前没有这条路径，现有 top-5 配准不变。
- Recommendation: 容量只保留一个来源，让满堆后的最坏槽、搜索停止条件和平面拟合的矩阵行数都跟这个容量走。保持现在的 5 近邻和 4 点或 5 点平面拟合。
- Confidence: High
