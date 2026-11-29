# 收掉后缀 2

- **状态：** 草案。第二轮已对照源码改过本文。步骤 1 和步骤 2 都已通过，结果写在对应步骤记录里。
- **日期：** 2026-11-28
- **结论：** 公开类保持 `sapphire::OdometryPipeline`。`pipeline` 与 `pipeline2` 收成这一套文件并删除 `Pipeline2`。`Registration2` 只改名，没有旧类可并。一共两步。每步之后只回放 Newer College `02_long_experiment`，失败则停止。
- **后续：** 按第 4 节改代码。每完成一步，按第 5 节回放同一条序列，把结果写回第 6 节。第 5 节的通过条件有一条不满足就停止，不开始下一步。

`method-b-only-migration.md` 在 Segments 1–6 里写明不内联 `Pipeline2`、不改名。那个决定到此为止。不要改那份迁移文档。

## 1. 目标与非目标

### 目标

对外仍是一个类：`sapphire::OdometryPipeline`，声明在 `src/sapphire/include/sapphire/system/pipeline.hpp`，实现在 `src/sapphire/src/system/pipeline.cpp`。

今天这个类同时做两件事。它构造私有的 `PoseGraphBackend`，地图轨迹、`finishMapping()`、快照和全局地图直接调用后端。它再构造唯一的 `Pipeline2`，把 `pushLidar` / `pushImu` 以及初始化、偏差、去畸变转过去；`latestResult()` 用 `Pipeline2` 的里程计样本乘上 `T_map_odom()`。`Pipeline2` 的声明在 `pipeline2.hpp`（33 行），实现在 `pipeline2.cpp`（239 行）。收完之后这两个文件删除，`Pipeline2` 这个类名删除。直接调用后端的公开方法留在 `OdometryPipeline` 上，不要搬进被删除的类。前端逻辑留在 `OdometryPipeline` 里，行为与现在的 Method B 相同。

`Registration2` 没有无后缀的旧类可并。仓库里没有 `registration.hpp`、`registration.cpp`，也没有类 `Registration`。它是唯一实现。第二步只改名：类名 `Registration`，文件 `registration.hpp` / `registration.cpp`。

ROS1、ROS2、NCLT 和现有测试继续构造 `OdometryPipeline`。公开方法签名保持不变，包括 `finishMapping()`、`kImuCoverageWait`、`pushLidar(const PointCloudConstPtr&)`。

### 非目标

- 不改配准、滤波、关键帧、回环阈值和 `registration2.cpp` 里的噪声常数。搬移和改名之后，这些字面量保持原值。
- 不改 `Config::MethodB`、TOML 段 `[methodB]`、`methodB.map_directory`，也不改 `finishMapping()` 这个方法名。文件合并不需要动这些键。
- 不处理 `exp09_cupola`。本计划不用它做回归，也不去修它。
- 不把 `sapphire_ros1` 与 `sapphire_ros2` 并成一个包。这里的 2 是 ROS 2。`src/sapphire_ros2/CMakeLists.txt` 里的 `sapphire_ros2_adapter` 同样不动。
- 不改 `gtsam::ISAM2`、`sensor_msgs` 意义上的 PointCloud2、平方距离成员 `dist2_` / `max_dist2_`、`ieskf.hpp` 里的 `g_2`，以及数据集、配置、序列名里的 2（`hilti_2022`、`exp14_basement_2`、`site2_*`、`S3E_Library_2`）。
- 不改 `eval/scripts/run_ate_benchmark.sh`，也不给它加子命令。第 5 节对 `ate_cases.py` 的改动只存在于一次回放前后，不是本合并的代码改动。
- 不跑全量。不设 `ATE_ALLOW_FULL=1`。不拷贝 bag。

## 2. 现状清单

搜索范围是 `src/sapphire`、`src/sapphire_ros1`、`src/sapphire_ros2` 的文件名和类名。文件名以 `2.hpp` / `2.cpp` 结尾的只有下面两对。类名以 2 结尾的只有 `Pipeline2` 和 `Registration2`。`src/sapphire_ros1` 和 `src/sapphire_ros2` 的源码里没有这两个名字。

### 要收成一套文件

| 现在 | 无后缀对应物 | 谁包含谁 | 谁在用 | 合并后留下 |
|---|---|---|---|---|
| `include/sapphire/odometry/pipeline2.hpp`，`src/odometry/pipeline2.cpp`，类 `Pipeline2` | `pipeline.hpp` / `pipeline.cpp`，类 `OdometryPipeline` | `pipeline.cpp` 包含 `pipeline2.hpp` 并持有 `std::unique_ptr<Pipeline2> pipeline2_`。`pipeline2.cpp` 包含 `pipeline.hpp`（`pipeline2.cpp` 第 68 行用 `OdometryPipeline::kImuCoverageWait`）和 `registration2.hpp`。`pipeline.hpp` 只前向声明 `Pipeline2`，不包含 `pipeline2.hpp` | 库目标 `sapphire` 同时编译这两个 cpp（`src/sapphire/CMakeLists.txt` 第 70 行和第 73 行）。ROS、NCLT、测试不包含 `pipeline2.hpp` | 只留 `pipeline.hpp` / `pipeline.cpp` 和类 `OdometryPipeline`。删除 `Pipeline2` 与 `pipeline2_` |

`OdometryPipeline` 是公开 API。`src/sapphire/CMakeLists.txt` 的 `install(DIRECTORY include/)` 会把 `include/` 下的头都装出去（只排除 `benchmarks` 和 `testing`），所以 `pipeline2.hpp` 今天也会被安装，尽管仓库内没有 ROS 节点包含它。

调用链：

- `src/sapphire_ros1/src/sapphire_ros.cpp` 包含 `pipeline.hpp`，构造 `sapphire::OdometryPipeline`。`src/sapphire_ros1/include/sapphire_ros1/sapphire_ros.hpp` 只前向声明 `OdometryPipeline`。
- `src/sapphire_ros2/include/sapphire_ros2/sapphire_ros.hpp` 包含 `pipeline.hpp`。`src/sapphire_ros2/src/sapphire_ros.cpp` 构造 `sapphire::OdometryPipeline`。
- `src/sapphire/benchmarks/nclt_replay.cpp` 包含 `pipeline.hpp`，成员类型是 `sapphire::OdometryPipeline`。
- 测试 `tests/map_directory_test.cpp`、`tests/pipeline_finalization_test.cpp`、`tests/pipeline2_imu_boundary_test.cpp` 同样只包含 `pipeline.hpp`。最后一个测试的文件名带 2，代码不引用类 `Pipeline2`；临时目录名和失败字符串里有字面量 `pipeline2`。
- `include/sapphire/backend/pose_graph.hpp` 第 10 行前向声明 `class Pipeline2`。私有段的友元是 `friend class OdometryPipeline`、`friend class Pipeline2`、`friend class PoseGraphFinalizationTest`。

`pose_graph.hpp` 里 `PoseGraphBackend` 的私有函数只有五个：构造函数、`addInertialFrame`、`setLiveCorrection`、`revisitExchange`、`localPlanes`。`recordOdometrySample` 在公有段。

`pipeline2.cpp` 对 `PoseGraphBackend` 的调用只有五处，没有别的：第 196 行的 `revisitExchange()` 和 `localPlanes()`，第 117 行的 `addInertialFrame`，第 126 行的 `setLiveCorrection`，第 127 行的 `recordOdometrySample`。前四处是私有的，最后一处是公有的。第 196 行在 `Pipeline2` 自己的构造函数里，由 `friend class Pipeline2` 覆盖，并把两个引用交给 `Impl`。第 117 行和第 126 行在 `Pipeline2::Impl::pushLidar` 里。`friend class Pipeline2` 只覆盖 `Pipeline2` 的成员函数。`Pipeline2::Impl` 是嵌套类，不能假定它沿用外层 friend。这两处今天能编过，也不构成合并后仍能编过的依据。

私有构造函数不在 `pipeline2.cpp`。`pipeline.cpp` 第 22 行由 `OdometryPipeline` 的构造函数调用，现有的 `friend class OdometryPipeline` 已经覆盖。

`tests/pose_graph_finalization_test.cpp` 通过 `PoseGraphFinalizationTest` 调用私有构造函数和 `addInertialFrame`。这个友元不带后缀 2，步骤 1 保留。

### 只改名，没有旧文件可并

| 现在 | 无后缀文件 | 谁包含谁 | 谁在用 | 改名后 |
|---|---|---|---|---|
| `include/sapphire/odometry/registration2.hpp`，`src/odometry/registration2.cpp`，类 `Registration2` | 没有 `registration.hpp` / `registration.cpp`，也没有类 `Registration` | `pipeline2.cpp`、`registration2.cpp`、`tests/registration2_test.cpp` 包含这个头。头里 `friend struct Registration2TestAccess`，测试在 `namespace sapphire` 里定义这个结构，并调用私有的 `updateRevisit` | 库目标编译 `registration2.cpp`。ROS 不包含这个头。测试目标 `sapphire_registration2_test` | `registration.hpp` / `registration.cpp`，类 `Registration`，友元 `RegistrationTestAccess`，测试文件 `tests/registration_test.cpp`，CMake 目标 `sapphire_registration_test` |

同一改名还覆盖这些符号，它们不是单独的类：`using State = bool (Registration2::*)()`。`&Registration2::initializeFilter` 只在头文件里，用作 `state_` 的初值和 `initialized()` 的比较。`registration2.cpp` 里的赋值只有 `&Registration2::initializeMap` 和 `&Registration2::track`。

`MeasureGroup` 定义在 `registration2.hpp`，名字里没有 2。它跟着头文件走。仓库里只有 `pipeline2.cpp` 和 `tests/registration2_test.cpp` 使用它。

`Registration2::VoxelSampler` 里的 `dist2_` 是平方距离，保留这个成员名。

测试文件 `tests/pipeline2_imu_boundary_test.cpp` 和 CMake 里的 `sapphire_pipeline2_imu_boundary_test` 没有对应的无后缀旧测试。它们跟着第一步改名，因为测的就是公开的 `OdometryPipeline`，文件名里的 2 只是历史类名。

### 名字里有 2，但不在本次清理里

| 名字 | 依据 | 处理 |
|---|---|---|
| `sapphire_ros1` 与 `sapphire_ros2`，以及 `add_library(sapphire_ros2_adapter ...)` | 两个 ROS 发行版的包装，都调用同一个 `OdometryPipeline` | 不动 |
| `gtsam::ISAM2` | `src/backend/submap.cpp` 使用的 GTSAM 类型。`Submap` 仍拥有自己的 ISAM2 | 不动 |
| `cloud_ingest.hpp` 注释和 `tests/cloud_ingest_test.cpp` 里的 PointCloud2 | ROS 点云消息，不是本库的第二套实现 | 不动 |
| `localmap.hpp` 的 `dist2_`、`max_dist2_`、`orders_min_dis2` | 平方距离 | 不动 |
| `utils.hpp` 注释 `Group2` | 查找表分组 | 不动 |
| `ieskf.hpp` 里 `STATE_DOF` 注释中的 `g_2` | 状态分量名字，类型本身不是后缀 2 类 | 不动 |
| `hilti_2022`、`exp*_2`、`site2_*`、`S3E_*_2`，以及 `docs/benchmarks/` 里带这些序列名的图 | 数据集和序列名 | 不动 |
| `external/tsl/robin_hash.h` 的模板参数 `K2` | 第三方头，已随 Robin Hood 依赖删除，不在仓库里 | 当时不改名；文件现已删除 |
| `licenses/voxel-bundle-GPL-2.0.txt` | 许可证文件名里的版本号 | 不动 |
| `friend class PoseGraphFinalizationTest` | 收尾测试访问私有后端，类名不以 2 结尾 | 保留 |

## 3. 合并原则

头文件和源文件一起收。第一步结束时，仓库里不再有 `pipeline2.hpp`、`pipeline2.cpp`、类名 `Pipeline2`。不留转发头，也不留 `using Pipeline2 = OdometryPipeline`。

一次只做一个能单独回放的逻辑改动。第一步是把前端搬进 `OdometryPipeline`，并按下面的友元规则接上私有后端调用。第二步是 `Registration2` 改名。两步的预期都是行为不变。第一步不要顺手改 `Registration2` 的类名；那时候 `pipeline.cpp` 仍包含 `registration2.hpp`。

公开类名保留 `OdometryPipeline`。ROS1 的 `sapphire_ros.cpp`、ROS2 的 `sapphire_ros.cpp`、NCLT 和测试都构造它。`Pipeline2` 不是它们包含的类型。改掉 `OdometryPipeline` 会把一次内部收文件变成对两个 ROS 包装和 NCLT 的 API 改名。

`OdometryPipeline` 的公开方法保持现有签名。头文件里已经内联的保持内联：`mapTrajectory()`、`finishMapping()`、`poseGraphSnapshot()`、`requestPoseGraphSnapshot()`、`requestPoseGraphMap()`、`latestPoseGraphMap()`。`finishMapping()` 继续直接调用 `pgo_backend_.finish()`。`keyframeCount()` 继续读 `pgo_backend_.stats().keyframes`。

实现继续放在 cpp 里，用私有嵌套类 `OdometryPipeline::Impl` 保存现在 `Pipeline2::Impl` 的数据。`pipeline.hpp` 不要包含 `registration2.hpp` 或 `voxelmap.hpp`，避免每个 ROS 翻译单元都看见配准和体素类型。析构函数保持在 cpp 里定义，这样头文件里的 `std::unique_ptr<Impl>` 可以指向不完整类型。现在 `~OdometryPipeline()` 已经在 `pipeline.cpp`。

成员顺序保持「先 `pgo_backend_`，后 `impl_`」。析构从后往前，`Impl` 先于 `PoseGraphBackend` 销毁。`Impl` 持有后端引用。`Impl` 的析构函数不要使用这处引用。

### 合并后的 friend

`pose_graph.hpp` 合并后只保留两个友元：

- `friend class OdometryPipeline` 保留。原因有三条：私有构造函数由 `OdometryPipeline` 的构造函数调用；`revisitExchange()` 和 `localPlanes()` 改由这个构造函数调用，再把引用交给 `Impl`；`addInertialFrame` 和 `setLiveCorrection` 改由 `OdometryPipeline` 自己的成员函数调用。
- `friend class PoseGraphFinalizationTest` 保留。`tests/pose_graph_finalization_test.cpp` 仍要用私有构造函数和 `addInertialFrame`。

删除 `class Pipeline2;` 和 `friend class Pipeline2;`。不要新增 `friend class OdometryPipeline::Impl`。`Impl` 是私有嵌套类，只在 cpp 里定义完整，`pose_graph.hpp` 不命名它。

`addInertialFrame` 和 `setLiveCorrection` 的调用点仍在现在 `Impl::pushLidar` 的那两行，但不直接碰 `PoseGraphBackend` 的私有函数。在 `OdometryPipeline` 上增加两个私有转发，函数体只有对应的那一次调用：

- `bool submitInertialFrame(InertialFrame&& frame);` 转发到 `pgo_backend_.addInertialFrame(std::move(frame))`。
- `void publishLiveCorrection(const Isometry3d& transform, double stamp, const Eigen::Vector3d& gravity_odom);` 转发到 `pgo_backend_.setLiveCorrection(...)`。

`InertialFrame` 在 `pose_graph.hpp` 里只有前向声明，完整定义在 `include/sapphire/backend/voxelmap.hpp`。转发函数在 `pipeline.hpp` 里用右值引用声明，在 `pipeline.cpp` 里定义并包含完整类型。`Impl` 保存 `OdometryPipeline&`，在那两行改调这两个私有函数。嵌套类可以调用外层类的私有成员；这不依赖它是否被 `PoseGraphBackend` 视为 friend。`recordOdometrySample` 仍由 `Impl` 直接调用，它是公有的。

不要为了收文件去改 `pose_graph.hpp` 的公有接口，也不要改这两个私有函数的含义。

`friend struct Registration2TestAccess` 留到步骤 2，与测试里的定义同时改成 `RegistrationTestAccess`。`updateRevisit` 保持私有。

## 4. 分步计划

两步都从干净的逻辑 diff 做起。工作区里若已有与这两步无关的未提交修改，不要混进同一次改动。第 5 节对 `eval/scripts/ate_cases.py` 的临时改动不属于这两步的 diff。

### 步骤 1：pipeline 与 pipeline2 收成一套

**状态：** 通过。原来的「未开始」保留在下面这条记录之前；这一步已经做完。

性质：行为不变的搬移，外加第 3 节那两个不含逻辑的私有转发。删除内部类 `Pipeline2`。

改这些文件：

- `src/sapphire/include/sapphire/system/pipeline.hpp`
  - 去掉 `class Pipeline2` 和 `std::unique_ptr<Pipeline2> pipeline2_`。
  - 增加私有 `class Impl`、`std::unique_ptr<Impl> impl_`，放在 `pgo_backend_` 后面。
  - 增加第 3 节的两个私有转发声明。不要包含 `registration2.hpp` 或 `voxelmap.hpp`。
  - 公开方法名单和已有的内联实现保持不动。类注释改为：实现就在这个类里，扫描时间来自点的时间戳。
- `src/sapphire/src/system/pipeline.cpp`
  - 并入现在 `pipeline2.cpp` 的前端：IMU 缓冲、`MeasureGroup`、`Registration2`、`shouldSubmit`、去畸变输出。`applyGlobalCorrection` 已经在这个文件里，留在原地，不要到 `pipeline2.cpp` 里再找一份。
  - 构造函数调用 `pgo_backend_.revisitExchange()` 和 `pgo_backend_.localPlanes()`，把引用交给 `Impl`。
  - 实现两个私有转发。`Impl::pushLidar` 里原来的 `addInertialFrame` / `setLiveCorrection` 改走转发。
  - 包含 `registration2.hpp`。在定义转发的翻译单元包含 `voxelmap.hpp`。不再包含 `pipeline2.hpp`。
  - 日志仍打印现有的 `[pipeline] ready: methodB`。
- `src/sapphire/include/sapphire/backend/pose_graph.hpp`
  - 删除 `class Pipeline2;` 和 `friend class Pipeline2;`。
  - 保留 `friend class OdometryPipeline;` 和 `friend class PoseGraphFinalizationTest;`。
- `src/sapphire/CMakeLists.txt`
  - 从 `add_library(sapphire ...)` 去掉 `src/odometry/pipeline2.cpp`。`src/system/pipeline.cpp` 和 `src/odometry/registration2.cpp` 留着。
  - 测试文件改名后，目标改为 `sapphire_pipeline_imu_boundary_test`，`add_executable` 与 `add_test` 的名字一致，并指向新路径。
- `src/sapphire/include/sapphire/frontend/imu_init.hpp`
  - 只改注释：结果仍由前端在 `initializeFilter` 之后填，不再写 `Pipeline2`。
- `src/sapphire/README.md`、`src/sapphire/README.zh.md`
  - 开头那句改成 `OdometryPipeline` 自己运行这套前端，不再写「始终运行 `Pipeline2`」。
- `src/sapphire/docs/DESIGN.md`
  - 这个文件在磁盘上。`src/sapphire/.gitignore` 第 11 行忽略 `/docs/DESIGN.md`，它不是核心库的提交内容。若还在，同步去掉 `Pipeline2` 作为第二套入口的说法。不因此把 `Registration2` 改掉，那是步骤 2。
- `src/sapphire/tests/pipeline2_imu_boundary_test.cpp`
  - 移到 `tests/pipeline_imu_boundary_test.cpp`。测试仍只包含 `pipeline.hpp`，仍构造 `OdometryPipeline`。临时目录名和失败字符串里的 `pipeline2` 一并改成 `pipeline`。断言条件不变。

删除：

- `src/sapphire/include/sapphire/odometry/pipeline2.hpp`
- `src/sapphire/src/odometry/pipeline2.cpp`

这一步不改 `registration2.hpp`、`registration2.cpp`、`Config::MethodB`、`finishMapping`，也不改 `eval/scripts/ate_cases.py` 的长期内容。

完成判据：

- `src/sapphire` 的头文件、源文件、测试、`CMakeLists.txt`、两份 README 和 `docs/DESIGN.md` 里不再有 `Pipeline2` 或 `pipeline2`。`docs/designs/method-b-only-migration.md` 和本文保留历史说法，不改迁移文档。
- `pose_graph.hpp` 不再前向声明或友元 `Pipeline2`，仍友元 `OdometryPipeline` 和 `PoseGraphFinalizationTest`。
- `OdometryPipeline` 的公开方法签名与这一步之前一致。
- `src/sapphire_ros1` 和 `src/sapphire_ros2` 没有为这一步改 include。
- 按第 5 节重建并回放。第 5 节的通过条件全部满足，这一步才算完成。

### 步骤 1 记录

- 状态：未开始
- 状态：通过
- 提交前改动摘要：搬移，不是改名。前端从 `Pipeline2` 收进 `OdometryPipeline`（`include/sapphire/system/pipeline.hpp`、`src/system/pipeline.cpp`）。私有嵌套 `Impl` 保存原来 `Pipeline2::Impl` 的数据。新增不含逻辑的私有转发 `submitInertialFrame`、`publishLiveCorrection`。`pose_graph.hpp` 删除 `Pipeline2` 的前向声明和友元，保留 `OdometryPipeline` 与 `PoseGraphFinalizationTest`。删除 `include/sapphire/odometry/pipeline2.hpp`、`src/odometry/pipeline2.cpp`。测试改为 `tests/pipeline_imu_boundary_test.cpp`，CMake 目标改为 `sapphire_pipeline_imu_boundary_test`。注释同步了 `imu_init.hpp`、`README.md`、`README.zh.md`、`docs/DESIGN.md`。没有改 `Registration2`、`Config::MethodB`、`finishMapping`，也没有把临时 `PARTIAL` 留在工作区。
- 构建：`catkin build sapphire_ros1` 通过。跑过 `build_ros1/sapphire_ros1/sapphire/sapphire_pipeline_imu_boundary_test`。二进制修改时间不早于这次构建开始，进程退出码 0。日志有 `[pipeline] ready: methodB`。
- 运行目录：`results/ate_runs/20261128T134434Z_partial`
- 序列：newer_college / 02_long_experiment
- status：ok
- coverage_ratio：1.0
- ate_rmse_m：0.27753204039210355
- 与基线 0.2806297813404446 的差：-0.00309774094834105（本次减基线，绝对值 0.00309774094834105，不超过 0.02）
- matched_poses / gt_poses：26257 / 26559
- 判定：通过
- PARTIAL 已恢复：是。回放结束后 `diff -u` 与两处 `cmp` 退出码都是 0，`ate_cases.py --mode partial` 回到原来四条。

### 步骤 2：Registration2 改名

**状态：** 通过。原来的「未开始」保留在下面的记录里。

只在步骤 1 满足第 5 节全部通过条件之后开始。包括 `ate_cases.py` 已经恢复。

性质：纯改名。没有第二份配准实现要合并。算法字面量不变。

改这些文件：

- 将 `src/sapphire/include/sapphire/odometry/registration2.hpp` 改为 `include/sapphire/frontend/registration.hpp`。
- 将 `src/sapphire/src/odometry/registration2.cpp` 改为 `src/frontend/registration.cpp`。
- 类名 `Registration2` 改为 `Registration`。头文件里的 `using State = bool (Registration2::*)()`、`state_ = &Registration2::initializeFilter`、`state_ != &Registration2::initializeFilter` 一起改。`registration2.cpp` 里对这个状态指针的赋值只有两处：第 174 行 `state_ = &Registration2::initializeMap`，第 197 行 `state_ = &Registration2::track`。cpp 里没有把状态设回 `initializeFilter` 的第三处。`Registration2::` 限定的成员定义，包括 `Registration2::VoxelSampler::`，随类名一起改。
- `friend struct Registration2TestAccess` 改为 `friend struct RegistrationTestAccess`。
- `pipeline.cpp` 改为包含 `registration.hpp`，成员类型改为 `Registration`。
- `tests/registration2_test.cpp` 改为 `tests/registration_test.cpp`，包含新头，测试访问结构改名，调用点一起改。
- `src/sapphire/CMakeLists.txt`：库源文件改为 `src/frontend/registration.cpp`；测试目标改为 `sapphire_registration_test`，`add_executable` 与 `add_test` 指向新文件。
- `src/sapphire/docs/DESIGN.md` 若仍在，把 `Registration2` 改成 `Registration`。它仍被 gitignore，不因此产生核心库提交。

删除旧路径上的 `registration2.hpp`、`registration2.cpp`、`registration2_test.cpp`。不留转发头。

这一步不改 `Config::MethodB`、`[methodB]`、`finishMapping`，也不改 `registration.cpp` 里的阈值和噪声常数。

完成判据：

- `src/sapphire` 的头文件、源文件、测试和 `CMakeLists.txt`，以及 `src/sapphire_ros1`、`src/sapphire_ros2`，不再有 `Registration2` 或 `registration2`。两份设计文档里的历史句子保留。
- `ISAM2`、`sapphire_ros2`、`dist2_` 仍在。
- 按第 5 节重建并回放。第 5 节的通过条件全部满足，这一步才算完成。

### 步骤 2 记录

- 状态：未开始
- 状态：通过
- 提交前改动摘要：纯改名。`include/sapphire/odometry/registration2.hpp`、`src/odometry/registration2.cpp`、`tests/registration2_test.cpp` 改为 `registration.hpp`、`registration.cpp`、`tests/registration_test.cpp`，旧路径已删除，没有转发头。类名 `Registration2` 改为 `Registration`，`Registration2TestAccess` 改为 `RegistrationTestAccess`。状态指针仍只有 `initializeMap` 与 `track` 两处赋值。`pipeline.cpp` 改为包含 `registration.hpp`，成员类型改为 `Registration`。`CMakeLists.txt` 的库源文件改为 `src/frontend/registration.cpp`，测试目标改为 `sapphire_registration_test`。`docs/DESIGN.md` 里的 `Registration2` 改为 `Registration`。没有改阈值、噪声常数、`dist2_`、`Config::MethodB` 或 `finishMapping`。
- 构建：`catkin build sapphire_ros1` 通过。跑过 `build_ros1/sapphire_ros1/sapphire/sapphire_registration_test`。二进制修改时间不早于这次构建开始，进程退出码 0。
- 运行目录：`results/ate_runs/20261128T144125Z_partial`
- 序列：newer_college / 02_long_experiment
- status：ok
- coverage_ratio：1.0
- ate_rmse_m：0.28291050640919074
- 与基线 0.2806297813404446 的差：0.00228072506874614（本次减基线，绝对值 0.00228072506874614，不超过 0.02）
- matched_poses / gt_poses：26242 / 26559
- 判定：通过
- PARTIAL 已恢复：是。回放结束后 `diff -u` 与两处 `cmp` 退出码都是 0，`ate_cases.py --mode partial` 回到原来四条。
- 残留：源码、测试、`CMakeLists.txt`、`src/sapphire_ros1`、`src/sapphire_ros2`、`eval` 里没有 `Pipeline2`、`pipeline2.hpp`、`pipeline2.cpp`、`Registration2`、`registration2.hpp`、`registration2.cpp`。两份设计文档保留历史句子。`build/` 与 `build_ros1/` 里仍有改名前的对象文件和旧测试二进制，不在本文清理范围。

## 5. 每步验证

默认只跑这一条。不要跑 `full`。两条步骤用同一条序列、同一条通过线。

### 选定的序列

Newer College `02_long_experiment`。

技能和 `eval/scripts/ate_cases.py` 都没有给序列打回环标记。当前 `PARTIAL` 里的 Newer College 是 `06_dynamic_spinning`。选择 `02_long_experiment` 只因为它在 `FULL` 里，而且真值轨迹大到能让本地回环的离开半径打开。依据是真值几何和下面两个半径，不是一份已记录的接受边数量。

本地回环半径在 `src/sapphire/src/backend/submap.cpp` 第 45–46 行：`match_radius = 18.`，`departure_radius = 22.`。第 568–569 行先要求离开超过 22 m，再允许进入 18 m。其后还有体素数和对齐条件。`src/sapphire/src/backend/submap_arxiv.cpp` 另有一套门：第 133 行离开超过 25 m，第 129 行搜索半径是 `std::min(90., 20. + .014 * travel_)`。选序列只用 22 m / 18 m 这一道门。

真值文件是 `results/ate_runs/20261128T113603Z_partial/newer_college_gt/02_long_experiment.tum` 和同目录的 `06_dynamic_spinning.tum`。位姿数与该次 `driver.log` 的 `rows=`、以及 `summary.json` 的 `gt_poses` 一致。时长是末帧时间减首帧时间。下采样是下标步长 25。中位帧间隔约 0.10 s，所以锚点间隔约 2.5 s。回访锚点的定义：按时间扫描这些锚点；某个较早锚点一旦与当前锚点距离大于 22 m，就记为已离开；若当前锚点距某个已离开、且时间早至少 30 s 的锚点不超过 18 m，则把当前锚点计一次。这是半径门能否在真值上打开，不是后端接受的边数。`run.log` 没有边计数。

| 序列 | 真值位姿 | 时长 | 包围盒对角线 | 步长 25 的路径长 | 终点离起点 | 按上面定义的回访锚点 |
|---|---:|---:|---:|---:|---:|---:|
| `06_dynamic_spinning` | 1197 | 119.6 s | 1.81 m | 18.7 m | 0.104 m | 0 |
| `02_long_experiment` | 26559 | 2655.7 s | 263.5 m | 2563.9 m | 0.061 m | 819，最早 162.5 s |

`06_dynamic_spinning` 的包围盒对角线是 1.81 m。第二轮按上面的定义复算了 `newer_college_gt` 里的两份 tum，上表在所写精度下一致：`06` 任意两点最大距离 1.48 m，到不了 22 m，本地回环的离开条件和归档那道 25 m 的门都不会成立；`02_long_experiment` 终点离起点 0.061 m，回访锚点 819。不换回归序列。`02_long_experiment.tum` 在 `newer_college_gt/` 和 `newer_college_eval/ground_truth/` 各有一份，sha256 都是 `2d85a8f307d7c974420358348ffe83398100555bac7684db2643797eb7e66e17`，与该次 `summary.json` 的 `gt_file.sha256` 相同。`06_dynamic_spinning.tum` 只在 `newer_college_gt/`。同一次 `summary.json` 里这条序列的 `gt_path_length_m` 是 `3063.422252294327`，那是未下采样的真值路径，不要和 2563.9 m 混成一个数。同一次回放在 `results/ate_runs/20261128T113603Z_partial/newer_college/02_long_experiment/map/places/` 写下 `0.bins` 到 `196.bins`，共 197 个文件，编号连续，说明子图有封存，不说明有接受边。

草案里的 818、2654.9 s、约 0.05 m、263.3 m、117.5 s、1.7 m、0.09 m，以及「锚点大约每 4 s」，没有计算脚本，和上表不一致，不要再引用。

`exp09_cupola` 不用。

### 回放前先编进回放实际运行的库

这条序列由 `sapphire_ros1_dev` 回放。`eval/scripts/ate_replay_one.sh` source 的是 `/workspace/devel_ros1/setup.bash`。`src/sapphire_ros1/CMakeLists.txt` 用 `add_subdirectory` 把核心库编进该包，二进制目录是 `${CMAKE_BINARY_DIR}/sapphire`，现有构建树里就是 `build_ros1/sapphire_ros1/sapphire/`。只改源文件、不重建的话，回放的仍是旧节点。

在工作区、开回放之前，用技能参考 `.agents/skills/sapphire-full-benchmark/references/execution.md` 里的 ROS 1 构建。该文件里的手工回放步骤作废，回放入口仍是下面的 `run_ate_benchmark.sh`。

```bash
docker exec sapphire_ros1_dev bash -lc '
  set +u
  source /opt/ros/noetic/setup.bash
  cd /workspace
  catkin config \
    --extend /opt/ros/noetic \
    --build-space /workspace/build_ros1 \
    --devel-space /workspace/devel_ros1 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
  catkin build sapphire_ros1
'
```

编不过就停止，不要回放，也不要开始下一步。这条序列不经过 `sapphire_ros_dev`，不要为它执行 `colcon build sapphire_ros2`。

构建前在宿主机记下时间。构建成功后只跑本步的新目标。二进制目录就是上面的 `build_ros1/sapphire_ros1/sapphire/`，和 `add_subdirectory(... "${CMAKE_BINARY_DIR}/sapphire")` 一致。技能没有另写测试入口。

```bash
date +%s > /tmp/sapphire-ate-build-start
```

把这一行放在 `catkin build` 之前。构建之后在宿主机检查，路径与容器里的 `/workspace` 是同一棵树：

- 步骤 1：`build_ros1/sapphire_ros1/sapphire/sapphire_pipeline_imu_boundary_test`
- 步骤 2：`build_ros1/sapphire_ros1/sapphire/sapphire_registration_test`

```bash
cd /home/bindeer/git/sapphire_ws
bin=build_ros1/sapphire_ros1/sapphire/sapphire_pipeline_imu_boundary_test
test -x "$bin"
test "$(stat -c %Y "$bin")" -ge "$(cat /tmp/sapphire-ate-build-start)"
docker exec sapphire_ros1_dev "/workspace/$bin"
```

步骤 2 把 `bin` 换成 `sapphire_registration_test`。两条检查有一条失败，或测试进程失败：停止，不要回放，不要开始下一步，不要跳过。不要改跑旧名 `sapphire_pipeline2_imu_boundary_test`、`sapphire_registration2_test`。

这个目录里已经有 2026-11-26 的 `sapphire_pipeline_test` 和 `sapphire_registration_test`。当前 `src/sapphire/CMakeLists.txt` 没有这两个目标。步骤 2 的新目标与旧文件同名，所以「文件存在」不能当成这次编出来了；修改时间必须不早于 `/tmp/sapphire-ate-build-start`。

### 只跑这一条的固定入口

`eval/scripts/run_ate_benchmark.sh` 只接受 `partial` 或 `full`。它从 `eval/scripts/ate_cases.py` 的 `PARTIAL` 或 `FULL` 读名单，一次一条。`ate_cases.py` 也只有 `--mode partial|full`。没有序列参数，也没有只选一条的环境变量。`ate_replay_one.sh` 是驱动脚本内部按条调用的，单独跑它不会写出本计划要的 `summary.json`，也不作为入口。

`results/ate_runs/20261128T104715Z_partial/driver.log` 和 `20261128T113603Z_partial/driver.log` 的首行写了 `SEQUENCE=newer_college/02_long_experiment`。那是当时的脚本打出来的。当前脚本的首行日志是 `MODE`、`RUN`、`copied_datasets`，没有 `SEQUENCE`。不要把那两份旧日志里的环境变量当成现在的命令。

要只跑 `02_long_experiment`，临时改 `PARTIAL`。脚本在回放之前就把名单写入 `cases.tsv`（`run_ate_benchmark.sh` 先重定向 `ate_cases.py` 的输出，再按这个文件逐条 `docker exec`）。`cases.tsv` 确认只有这一条之后立刻恢复，不要等前台命令结束，也不要等约 46 分钟的回放结束。评分读的是已经写好的 `cases.tsv`。这不是本合并的永久改动，不要提交，也不要留在工作区里。`eval/scripts/ate_cases.py` 不在 `src/sapphire` 这个 git 仓库里；工作区根目录也不是 git 仓库。不要用 `git checkout`。它仍会被下一次 `partial` 读到，所以必须恢复。通过条件里的 `diff -u` 必须为空。

现在的四条是：

```python
PARTIAL = (
    ("hilti_2022", "exp14_basement_2"),
    ("hilti_2023", "site1_handheld_1"),
    ("newer_college", "06_dynamic_spinning"),
    ("s3e", "S3E_Dormitory_1"),
)
```

下面几步都在 `/home/bindeer/git/sapphire_ws` 执行。改文件之前先确认当前就是上面四条；不是就停止，不要改文件，也不要回放。

```bash
cd /home/bindeer/git/sapphire_ws
python3 eval/scripts/ate_cases.py --mode partial | tee /tmp/sapphire-ate_cases.partial-before.txt
printf '%s\n' \
  $'hilti_2022\texp14_basement_2' \
  $'hilti_2023\tsite1_handheld_1' \
  $'newer_college\t06_dynamic_spinning' \
  $'s3e\tS3E_Dormitory_1' \
  > /tmp/sapphire-ate_cases.partial-expected.txt
cmp /tmp/sapphire-ate_cases.partial-before.txt /tmp/sapphire-ate_cases.partial-expected.txt
```

`cmp` 非 0 就停止。通过后再记录原文件，然后只改 `PARTIAL`：

```bash
cp -a eval/scripts/ate_cases.py /tmp/sapphire-ate_cases.py.step-backup
sha256sum eval/scripts/ate_cases.py > /tmp/sapphire-ate_cases.py.sha256
readlink -f results/ate_runs/latest_partial > /tmp/sapphire-ate-prev-latest.txt || true
```

改成：

```python
PARTIAL = (
    ("newer_college", "02_long_experiment"),
)
```

改完立刻核对标准输出只有这一行。`cmp` 非 0 就执行后面的恢复命令，停止，不要启动回放。

```bash
python3 eval/scripts/ate_cases.py --mode partial | tee /tmp/sapphire-ate_cases.partial-one.txt
printf '%s\n' $'newer_college\t02_long_experiment' > /tmp/sapphire-ate_cases.partial-one-expected.txt
cmp /tmp/sapphire-ate_cases.partial-one.txt /tmp/sapphire-ate_cases.partial-one-expected.txt
```

开跑前确认没有回放在跑。锁是 `results/ate_runs/suite.lock`。第二份会立刻失败并打印 `another ATE benchmark is already running`。不要为了抢锁去杀容器 PID 1，不要动这把锁。

不要设置 `ATE_ALLOW_FULL`、`ATE_COPY_BAGS`、`ATE_RVIZ`、`ATE_RUN_ROOT`。默认 `ATE_WORKERS=1`，默认 `ATE_RVIZ=true`，打开 `src/sapphire_ros1/launch/display.rviz`。下面的基线就是 `rviz=true` 跑出来的。RViz 要出现在用户能看到的桌面上。显示没通就先修好再播，不要并行另开一条。

前台执行会把恢复拖到回放结束。在同一个 shell 里后台启动，`nohup` 避免这个 shell 挂断时把回放一起杀掉。不要退出这个 shell，后面还要 `wait`。

```bash
nohup bash eval/scripts/run_ate_benchmark.sh partial > /tmp/sapphire-ate-step.nohup 2>&1 &
echo $! > /tmp/sapphire-ate-step.pid
```

然后等到新的 `latest_partial` 出现，并且它的 `cases.tsv` 恰好是这一行。脚本先更新 `latest_partial`，再写 `cases.tsv`。空文件要继续等，不要把上一次 partial 的 `cases.tsv` 当成这次。

```bash
prev=$(cat /tmp/sapphire-ate-prev-latest.txt 2>/dev/null || true)
run=""
ok=0
stable=""
for _ in $(seq 1 120); do
  if ! kill -0 "$(cat /tmp/sapphire-ate-step.pid)" 2>/dev/null; then
    break
  fi
  cur=$(readlink -f results/ate_runs/latest_partial 2>/dev/null || true)
  if [[ -n "$cur" && "$cur" != "$prev" && -f "$cur/cases.tsv" ]]; then
    run=$cur
    if cmp -s "$cur/cases.tsv" /tmp/sapphire-ate_cases.partial-one-expected.txt; then
      ok=1
      break
    fi
    now=$(cat "$cur/cases.tsv")
    if [[ -n "$now" && "$now" == "$stable" ]]; then
      break
    fi
    stable=$now
  fi
  sleep 1
done
printf '%s\n' "ok=$ok run=$run"
```

连续两次读到同一份非空内容、且和那一行不同，才算名单写错。只看到半行时继续等。`ok` 不是 1：这次不能当回归，也不要 `wait`。向容器里的 rosbag、roslaunch、`sapphire_ros_node`、rviz 和对应 rosmaster 发 SIGINT，不要杀容器 PID 1，不要删 `results/ate_runs/suite.lock`。然后 `kill "$(cat /tmp/sapphire-ate-step.pid)"`，让宿主机脚本退出并放开 flock。接着执行下面的恢复命令。恢复检查通过之前，第 6 节记「PARTIAL 已恢复：否」，不要开始下一步。

`ok` 为 1 时立刻恢复，不要等回放结束：

```bash
cp -a /tmp/sapphire-ate_cases.py.step-backup eval/scripts/ate_cases.py
cmp /tmp/sapphire-ate_cases.py.step-backup eval/scripts/ate_cases.py
sha256sum -c /tmp/sapphire-ate_cases.py.sha256
diff -u /tmp/sapphire-ate_cases.py.step-backup eval/scripts/ate_cases.py
python3 eval/scripts/ate_cases.py --mode partial | tee /tmp/sapphire-ate_cases.partial-after.txt
cmp /tmp/sapphire-ate_cases.partial-after.txt /tmp/sapphire-ate_cases.partial-expected.txt
```

`diff -u` 必须没有输出，两个 `cmp` 和 `sha256sum -c` 的退出码都必须是 0。有一条失败就按本节写死的四条手工把 `PARTIAL` 写回去，再跑最后两行。仍然对不上：停止，不要提交，第 6 节记「PARTIAL 已恢复：否」。备份文件丢了也手工写回这四条，不要用 `git checkout`。

恢复检查通过之后再等回放结束：

```bash
wait "$(cat /tmp/sapphire-ate-step.pid)"
```

预期耗时约 46 分钟，含回放和评分。依据是同一条、`rviz=true` 的两次 `driver.log`：`20261128T104715Z_partial` 从 18:47:15 到 `ATE_DONE` 19:33:28，`20261128T113603Z_partial` 从 19:36:03 到 `ATE_DONE` 20:22:07（均为 +08:00）。

写第 6 节之前再查一次。有输出或退出码非 0：这一步失败，`PARTIAL 已恢复` 记否，不开始下一步。

```bash
diff -u /tmp/sapphire-ate_cases.py.step-backup eval/scripts/ate_cases.py
cmp /tmp/sapphire-ate_cases.py.step-backup eval/scripts/ate_cases.py
cmp /tmp/sapphire-ate_cases.partial-after.txt /tmp/sapphire-ate_cases.partial-expected.txt
```

### 结果在哪，怎样算通过

脚本把结果写到 `results/ate_runs/<UTC 时间戳>_partial/`。时间戳格式是 `date -u +%Y%m%dT%H%M%SZ`。`results/ate_runs/latest_partial` 指向最近一次 partial。

看这三处：

- `driver.log`：没有 `CASE_FAIL newer_college/02_long_experiment`，没有 `EVALUATE_FAILED`。当前脚本在评分失败时打印 `EVALUATE_FAILED`，结束时仍打印 `ATE_DONE`，所以单凭 `ATE_DONE` 不能算通过。
- `cases.tsv`：只有一行 `newer_college`、`02_long_experiment`。多了别的序列，说明名单没有收成一条，这次不能当本步回归。
- `summary.json` 的 `records` 里 `family == newer_college` 且 `sequence == 02_long_experiment` 的那一条。`summary.md` 的表应与它一致。比较用这一条的 `ate_rmse_m`，不用 `aggregates_rmse_m`。这次基线文件里两者数字相同，只是因为 `records` 只有一条。

通过条件，四条都要满足：

1. 这一条的 `status` 为 `ok`，`coverage_ratio` 为 `1.0`。
2. 这一条的 `ate_rmse_m` 与基线 `0.2806297813404446` 的差的绝对值不超过 `0.02` m。
3. `records` 里只有这一条序列。
4. 回放结束后 `diff -u /tmp/sapphire-ate_cases.py.step-backup eval/scripts/ate_cases.py` 没有输出，且 `cmp` 退出码为 0。工作区里的 `ate_cases.py` 必须回到改前内容。

基线文件 `results/ate_runs/20261128T113603Z_partial/summary.json` 存在。`records` 只有一条，就是 `newer_college` / `02_long_experiment`：`status` 为 `ok`，`coverage_ratio` 为 `1.0`，`ate_rmse_m` 为 `0.2806297813404446`，`matched_poses` 26379，`gt_poses` 26559。文件里 `"rviz": true`。同日上一次 `results/ate_runs/20261128T104715Z_partial/summary.json` 同样只有这一条序列，`rviz` 为 true，`ate_rmse_m` 为 `0.28418123739790013`，`matched_poses` 为 26331。两条 RMSE 相差 `0.00355145605745553` m。两次匹配位姿差 48，所以不把位姿条数写成相等。`0.02` m 约为这个重复差的 5.6 倍，它来自这两次重复，不是算法规格。`results/ate_runs/20261126T154311Z_full/summary.md` 里同序列的 `0.4089188405427851` 是更早一次全量，不用它当通过线。

任一条不满足：这一步失败。先把 `PARTIAL` 恢复到原来的四条并让第 4 条检查通过，再把失败数字写进第 6 节，停止，不开始下一步。不要改阈值或算法去把 ATE 救回来。

## 6. 文档回写格式

每步完成后，在对应小节下面追加一块，保留「未开始」那一行作为历史，把状态改成实际结果。数字从当次 `summary.json` 里那一条 `records` 抄，不改基线数字。

```text
### 步骤 N 记录

- 状态：未开始
- 提交前改动摘要：
- 构建：`catkin build sapphire_ros1` 是否通过；跑过的测试目标
- 运行目录：`results/ate_runs/<时间戳>_partial`
- 序列：newer_college / 02_long_experiment
- status：
- coverage_ratio：
- ate_rmse_m：
- 与基线 0.2806297813404446 的差：
- matched_poses / gt_poses：
- 判定：通过或失败
- PARTIAL 已恢复：是或否
```

步骤 1 和步骤 2 各写一块。失败时也写，并在判定里写明停止后续步骤。`PARTIAL 已恢复：是` 只在回放后的 `diff -u` 为空、且 `python3 eval/scripts/ate_cases.py --mode partial` 与改前四条一致时填写。为否时停止后续步骤。

改动摘要写清动过的路径、删掉的路径，以及这是搬移还是改名。不要把 ATE 目录、临时 `PARTIAL` 或数据集拷贝写进核心库的提交。

## 7. 风险

- **已安装的公开头。** `install(DIRECTORY include/)` 今天会安装 `pipeline2.hpp` 和 `registration2.hpp`。仓库内的 ROS、NCLT、测试不包含它们。删除后不提供同名转发头。仓库外若有人直接包含这两个路径，会在下次安装后编不过。
- **友元。** 步骤 1 删除 `friend class Pipeline2`，保留 `friend class OdometryPipeline` 和 `friend class PoseGraphFinalizationTest`。不要新增 `friend class OdometryPipeline::Impl`。`addInertialFrame` 和 `setLiveCorrection` 只经 `OdometryPipeline` 的两个私有转发调用。不要只把 `Pipeline2::Impl` 改名为嵌套 `Impl` 就假设私有访问还在。`friend struct Registration2TestAccess` 与测试里的定义必须在步骤 2 同一次改名，否则 `updateRevisit` 仍是私有，测试编不过。
- **析构顺序。** `impl_` 必须声明在 `pgo_backend_` 之后。`Impl` 的析构函数不要使用后端引用。
- **测试文件名。** `pipeline2_imu_boundary_test.cpp` 和 `registration2_test.cpp` 是 CMake 目标名的来源。改了文件就要改 `add_executable` 和 `add_test`。回放前跑的是 `build_ros1/sapphire_ros1/sapphire/` 下、这次构建写出的新目标。同目录里 2026-11-26 的 `sapphire_pipeline_test`、`sapphire_registration_test` 不是当前 CMake 目标。没编出来就停止，不要跳过，也不要改跑旧名。
- **不能盲删的符号。** `OdometryPipeline`、`finishMapping`、`kImuCoverageWait`、`Config::MethodB`、`MeasureGroup`、`iEskf`、`LocalMap`、`RevisitExchange`、`gtsam::ISAM2`、`dist2_`、`sapphire_ros2`、`PoseGraphFinalizationTest` 都不是这次要删除的后缀 2 类。`imu_init.hpp` 仍要留着，`imuInitResult()` 还返回 `ImuInitializer::Result`。
- **回放测到的是 devel 空间里的节点。** 漏掉 `catkin build sapphire_ros1` 时，ATE 会给旧二进制一个「通过」。
- **临时名单。** `PARTIAL` 在新的 `cases.tsv` 确认只有一行之后就要恢复。回放结束后 `diff -u` 必须为空。忘了恢复时，下一次默认部分回放会只剩 `02_long_experiment`。恢复失败则停止后续步骤。
- **容差。** `0.02` m 来自同日两次 `02_long_experiment` 记录的 `0.00355145605745553` m 差距，不是算法规格。审阅若要改门槛，改的是本文这一节，不是去调滤波器。

## 8. 审阅记录

第一轮只改了本文，没有改代码。核对过的事实：

- 公开类仍是 `OdometryPipeline`。ROS1、ROS2 和 NCLT 构造的都是它，不是 `Pipeline2`。
- 文件名以 `2.hpp` / `2.cpp` 结尾的只有 `pipeline2` 与 `registration2` 两对。类名以 2 结尾的只有 `Pipeline2` 和 `Registration2`。`sapphire_ros2_adapter`、`ISAM2`、PointCloud2、`dist2_`、`g_2`、`Group2`、序列名和 `GPL-2.0` 许可证不在本次范围。
- `run_ate_benchmark.sh` 与 `ate_cases.py` 都只有 `partial|full`。单序列做法改为临时改 `PARTIAL` 并在 `cases.tsv` 写出后立即恢复，不是合并的永久改动。
- 回环几何改为对 `newer_college_gt/02_long_experiment.tum` 和 `06_dynamic_spinning.tum` 的复算。草案里的 818、2654.9 s、0.05 m、263.3 m、117.5 s 和「每 4 s」没有脚本，已换成本文的定义和数字。22 m / 18 m 来自 `submap.cpp` 第 45–46 行。
- 合并后删除 `friend class Pipeline2`，保留 `friend class OdometryPipeline` 和 `friend class PoseGraphFinalizationTest`。不友元嵌套 `Impl`；`addInertialFrame` 与 `setLiveCorrection` 经 `OdometryPipeline` 的私有转发调用。
- 基线 `0.2806297813404446` 是 `results/ate_runs/20261128T113603Z_partial/summary.json` 里唯一一条 `02_long_experiment` 记录的 `ate_rmse_m`，不是别的序列，也不是多序列汇总。同日另一次同序列记录是 `0.28418123739790013`。任一条通过条件失败则停止后续步骤。
- `applyGlobalCorrection` 已经在 `pipeline.cpp`，不在 `pipeline2.cpp`。`docs/DESIGN.md` 被 `src/sapphire/.gitignore` 忽略。

第二轮只改了本文，没有改代码。改过的事实：

- 恢复改成可执行检查。改前用 `cmp` 确认四条，并记下 `sha256` 和备份。后台启动 `partial`。新的 `cases.tsv` 与这一行一致后立刻从备份写回；连续两次读到同一份非空且不同的内容，则停掉这次回放并恢复。`diff -u` 与 `cmp` 必须为空。回放结束、写第 6 节之前再查一次。这不是合并的永久改动。不要用 `git checkout`。不要设置 `ATE_RUN_ROOT`。
- 按原文定义复算了 `newer_college_gt` 的两份 tum，表内数字在所写精度下一致。`06` 任意两点最大距离 1.48 m。`02` 的两份 tum 与 `summary.json` 的 `gt_file.sha256` 相同，都是 `2d85a8f307d7c974420358348ffe83398100555bac7684db2643797eb7e66e17`。`06` 只在 `newer_college_gt/`。不换序列。归档门的行号写成 `submap_arxiv.cpp` 第 129 行和第 133 行。
- `pose_graph.hpp` 的私有函数只有构造函数、`addInertialFrame`、`setLiveCorrection`、`revisitExchange`、`localPlanes`。`pipeline2.cpp` 只有这四处私有调用，加上公有的 `recordOdometrySample`。构造函数在 `pipeline.cpp` 第 22 行。友元规则不改。
- `registration2.cpp` 里状态指针的赋值只有第 174 行 `initializeMap` 和第 197 行 `track`。`initializeFilter` 只在头文件里。
- 测试目录仍是 `build_ros1/sapphire_ros1/sapphire/`。该目录已有 2026-11-26 的 `sapphire_pipeline_test` 和 `sapphire_registration_test`，当前 CMake 没有这两个目标。新二进制的修改时间必须不早于这次构建开始，否则停止，不要跳过。
- 基线两个 RMSE、公开类名 `OdometryPipeline`、以及类名以 2 结尾的只有 `Pipeline2` 和 `Registration2`，复核后没有改。
