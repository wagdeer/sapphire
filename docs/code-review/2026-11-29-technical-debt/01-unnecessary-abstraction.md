Mode: Technical Debt Audit
Scope: src/sapphire 里被标成「查过并丢弃」的类型，以及为核对它们而打开的公开头、实现、测试和安装入口。只查不必要的类型和抽象。
Baseline: 当前工作树。`git rev-parse HEAD` 为 `4440a52cb1ff93105fb203162e7f80e276c889bb`。`git status --short` 不干净，只有 `docs/designs/method-b-only-migration.md` 被修改。该文件不是本次约束来源，没有把它当成架构约束，也没有改动它。
本类查过的文件：
- 公开头：`include/sapphire/common/{types,tum,config}.hpp`，`include/sapphire/common/cloud_ingest.hpp` 的 `IngestConfig` 与 `LidarTimeSession` 构造，`include/sapphire/frontend/{imu_init,ieskf,localmap,registration}.hpp`，`include/sapphire/system/pipeline.hpp`，`include/sapphire/backend/archive.hpp` 的 `MapExchange` 到 `Archive` 公开声明，`include/sapphire/backend/pose_graph.hpp` 的公开接口和 `PoseGraphFinalizationTest` 友元，`include/sapphire/backend/voxelmap.hpp` 的 `Moments` 与 `GaussianVoxelMap` 声明。
- 实现：`src/system/pipeline.cpp` 里 `init_result_` 的填写和 `imuInitResult()`；`src/common/config.cpp` 的 `isLegacyIgnored` 与数字字段表里 `imu.gravity`、`pgo.map_voxel_size`；`src/frontend/registration.cpp` 的 `VoxelSampler`、构造、`initializeFilter`、`observe` 里的 `KNNHeap`；`src/backend/pose_graph.cpp` 的 `SubmapState` 队列、校正和 `globalMap(config_.pgo.map_voxel_size)`。
- 测试源码：`tests/cloud_ingest_test.cpp` 的 `Builder`，`tests/pipeline_imu_boundary_test.cpp` 的 `TemporaryMap`，`tests/{map_directory,pipeline_finalization,pose_graph_finalization}_test.cpp` 的 `TemporaryDirectory`，`tests/pose_graph_finalization_test.cpp` 的 `PoseGraphFinalizationTest`，`tests/registration_test.cpp` 的 `RegistrationTestAccess` 与 `RevisitFixture`，`tests/config_test.cpp` 的重力断言和 `RootProfile`。只读，未执行。
- 安装：`CMakeLists.txt` 的安装段（`install(DIRECTORY include/)`，排除 `testing`），以及 `cmake/sapphireConfig.cmake.in`。该文件只查找依赖并包含 `sapphireTargets.cmake`，不声明库类型。
查过的测试/调用点：
- 符号：`ImuInitializer`、`ImuInitConfig`、`ImuConfig`、`gravity_mag`、`imu.gravity`、`imu.init`、`NavigationState`、`RegistrationConfig`、`STATE_DOF`、`KNNHeap`、`LocalMap<`、`getTopK`、`getTopK_VN`、`config.pgo.`、`makeLidarTimeSession`、`IngestConfig`、`PointCluster`、`Moments`。
- `RegistrationConfig`、`NavigationState`、`iEskf::STATE_DOF` 在 `src/sapphire` 的头和实现里只有定义。`STATE_DOF` 没有被 `dx_` 或别的成员使用，名义状态用的是 `STATE`。
覆盖限制：
- 没有读 `external/`、`website/`、`benchmarks/`、`docs/designs/`、`docs/robust-frontend/`、`tools/`、`scripts/`、`skill/`、`.github/`、`README.zh.md`。既有 `docs/code-review/` 报告没有当作证据。
- 没有打开 `src/sapphire_ros1` 和 `src/sapphire_ros2`。安装头不能排除库外按名字引用。这是 05 的证据缺口，本类不把无库内使用者的公开类型写成待核实的多余抽象。
- `docs/eskf_on_gal3.md` 和 `docs/occupancy_grid.md` 不存在。本类不依赖 Gal(3) 方程或占据栅格契约。
- `cfg/` 下 10 个 profile 只核对了文件个数，没有逐行读。某个配置字段是否进入运行时，以打开过的 `src/common/config.cpp` 字段表和 `isLegacyIgnored` 为准。
- 没有重读 `src/common/tum.cpp`、`src/common/voxel_filter.cpp`、`src/frontend/ieskf.cpp`、`src/backend/archive.cpp`、`src/backend/submap.cpp`、`src/backend/voxelmap.cpp` 的函数体，也没有重读 `include/sapphire/common/{utils,ring_buffer,voxel_filter}.hpp`、`include/sapphire/backend/submap.hpp`，以及 `tests/{tum,voxelmap_io,ring_buffer,voxel_filter,wrapper_contract}_test.cpp`。这些路径不在本次已核对范围里。
- 测试只读源码，未执行。
- `PointCluster` 与 `Moments` 都在累加矩。两边的更新公式没有重推，是否在不变量上分叉留给 04。
- 公开头里没有库内使用者的类型，根因是没有使用者，留给 `05-dead-code.md`。
- `LocalMap` 未使用的 `Scalar` 参数、`KNNHeap` 把最坏槽位写死成 5，当前实例化都是 `K = 5`，与展开一致。改参数才会露出来，更接近死参数或控制流假设，分别留给 05 和 03。
- `ImuInitConfig` 的 C++ 路径是 `imu.init.gravity_mag`，TOML 键是 `imu.gravity`，`[imu.init]` 被 `isLegacyIgnored` 忽略。类型仍是加载器、`Registration` 和测试在用的配置槽。名字和键不一致留给 03。
- `IngestConfig` 与 `Config::Sensor::Lidar` 字段相同。库内唯一的字段转移在 `makeLidarTimeSession`。`IngestConfig` 还被 `ingest`、`classifyTime`、`LidarTimeSession` 和摄入测试使用，所以它本身不是空包装。以后只改一边的风险留给 04。
- `Config::Pgo` 里，本次在 `src/` 搜到的算法读取只有 `pose_graph.cpp` 的 `pgo.map_voxel_size`。`isLegacyIgnored` 列出的其余 `pgo.*` 键留给 05。类型本身仍承载全局地图叶子。
结果计数：确定缺陷 0，维护风险 0，待核实 0

No Findings

Scope and coverage:
- 范围是上面列出的、本次重新打开过的类型。基线见摘要。
- 标准是：类型要有第二个真实使用者，或者守住所有权、校验、生命周期、稳定公开边界中的至少一项。只有一个调用点、可以改成自由函数、名字像临时的，都不够。

Reviewed:
- 重新打开后仍然算边界的类型：`ImuData::isFinite`；`OdomFrameSample` 与 `OdometryResult` 在 `pipeline.cpp` 里分开存放，`latestResult()` 才调用 `applyGlobalCorrection`；`MapExchange` 保存当前目标和退休目标；`RevisitExchange`、`LocalPlaneExchange` 把两条交换通道分成不同的类型，`Registration` 同时持有这两个引用；`Archive`、`PoseGraphBackend`、`OdometryPipeline` 的 pimpl；`TumWriteResult` 与 `TrajectorySaveReport` 在头文件里区分写出计数和 `IoFailure`；`VoxelSampler` 保留离体素中心最近的原始点；`SubmapState` 拥有封存队列和重力对齐校正。`applyGlobalCorrection` 的函数体、TUM 写出实现没有在本次重读。
- 查过并丢弃的候选：
  - `ImuInitializer`：类上没有数据成员和方法。`pipeline.cpp` 在 `Registration` 完成初始化后，用滤波器状态、`accelerationStd()` 和 `accelerationScale()` 填写嵌套的 `Result`。`imuInitResult()` 在未初始化时抛 `std::logic_error`，否则返回这份结果。这是安装头里的公开返回类型。
  - `ImuInitConfig`、`ImuConfig`：只有重力标量。`loadConfig` 把 `imu.gravity` 按正数写入 `imu.init.gravity_mag`。`Registration` 构造读取它，`initializeFilter` 用它确定重力方向和加速度尺度。公开配置槽还在用。
  - `RegistrationConfig`、`NavigationState`、`iEskf::STATE_DOF`：在 `src/sapphire` 里只有定义。没有使用者，留给 05，不在本类判成多余抽象。
  - `KNNHeap`：`LocalMap` 和 `Registration` 都只写 `KNNHeap<5, ...>`。`update_worst_unrolled` 只比较 5 个槽，和这两个实例化一致。`observe` 在需要邻域时 `reset`、调用 `getTopK`，`count < 4` 则丢掉该点，否则用 `points_` 拟合平面。堆守住这次查询的 top-5。
  - `LocalMap` 的第二个模板参数 `Scalar`：成员和方法体都不使用它。唯一实例化是 `Registration` 里的 `LocalMap<V3, scalar>`。地图类守住体素容量和最近邻，空参数留给 05。
  - 测试里的 `Builder`、`TemporaryDirectory`、`TemporaryMap`、`RegistrationTestAccess`、`RevisitFixture`、`RootProfile`、`PoseGraphFinalizationTest`：`Builder` 持有合成点云的字段布局；三个临时目录类型在析构时删除目录；`RegistrationTestAccess` 是调用私有 `updateRevisit` 的友元入口；`RevisitFixture` 拥有测试用的平面地图和 `Registration`；`RootProfile` 是配置测试的期望表；`PoseGraphFinalizationTest` 是安装头里声明的友元，用来调用私有构造和 `addInertialFrame`。它们不构成库算法里的一层空转。

Residual limitations:
- 见摘要的覆盖限制。没有把未读目录或未重读的实现说成已审查。
- `voxelmap.cpp` 里 BA 类型的数值正确性不在本类结论里，本次也没有重读那些函数体。
