Mode: Technical Debt Audit
Scope: src/sapphire 的公开头、对应实现、CMake 目标链接和与职责边界有关的测试源码。只查职责纠缠和模块边界。
Baseline: 当前工作树。`git rev-parse HEAD` 为 `4440a52cb1ff93105fb203162e7f80e276c889bb`。`git status --short` 不干净，只有 `docs/designs/method-b-only-migration.md` 被修改。该文件不是本次约束来源，没有把它当成架构约束，也没有改动它。
本类查过的文件：
- 公开头全部 16 个：`include/sapphire/common/{types,utils,config,tum,voxel_filter,cloud_ingest,ring_buffer}.hpp`，`include/sapphire/frontend/{ieskf,localmap,registration,imu_init}.hpp`，`include/sapphire/backend/{archive,pose_graph,voxelmap,submap}.hpp`，`include/sapphire/system/pipeline.hpp`。
- 实现：`src/system/pipeline.cpp` 全文；`src/backend/pose_graph.cpp` 全文；`src/backend/submap.cpp` 的打包、封存、局部回环、全局回环、回访发布和 ISAM2 成员；`src/backend/archive.cpp` 的目录创建、块读写、地点索引和回访拼图；`src/backend/voxelmap.cpp` 的 `Moments::fit`、`GaussianVoxelMap::{insert,lookup,write,read}`，以及 `adjustInertial` 的入口；`src/common/config.cpp` 的遗留键、`loadConfig`、`validateConfig`、`requireFreshMapDirectory`；`src/frontend/registration.cpp` 的构造、`observe`、`updateRevisit`、`verifyRevisit`；`src/common/tum.cpp` 的写出入口。`src/frontend/ieskf.cpp` 和 `src/common/voxel_filter.cpp` 核对了包含和符号，没有文件或 ROS 调用。
- `CMakeLists.txt` 的 `add_library(sapphire)` 源文件列表和 `target_link_libraries`。`cmake/sapphireConfig.cmake.in` 已通读：`find_dependency` 只有 Eigen3、spdlog、PCL common、GTSAM、OpenMP、small_gicp、Threads、TBB、tomlplusplus。
- 约束：`README.md`、`docs/DESIGN.md`、`docs/DATASET_REPLAY.md`。`docs/eskf_on_gal3.md` 和 `docs/occupancy_grid.md` 不存在。
查过的测试/调用点：
- 符号与调用：`loadConfig`、`validateConfig`、`requireFreshMapDirectory`、`trajectoryOutputPath`、`writeTumTrajectory`、`saveMapTrajectory`、`GaussianVoxelMap::write`、`GaussianVoxelMap::read`、`Archive::{write,read,indexAndQuery,publishRevisit}`、`Submap::{update,seal,globalMap}`、`adjustInertial`、`PoseGraphBackend::{finish,addInertialFrame,recordOdometrySample,requestGlobalMap}`、`OdometryPipeline::{pushLidar,finishMapping,latestResult,mapTrajectory}`、`Registration::{process,observe,rememberKeyframe,verifyRevisit}`。
- 在 `include/`、`src/`、`CMakeLists.txt`、`cmake/` 搜索 `rclcpp`、`rosbag`、`sensor_msgs`、`nav_msgs`、`geometry_msgs`、`tf2`、`roscpp`、`ros::`、`ROS_`、`rcl_`、`ament_`、`catkin`，并对 `ros` 做了不区分大小写搜索。`src/` 里的 `ros` 子串都是 `cross` 等无关词。公开头里的命中都是注释：`cloud_ingest.hpp` 写明核心不解析 `sensor_msgs`；`pipeline.hpp` 和 `pose_graph.hpp` 写无 ROS 依赖；`config.hpp` 与 `types.hpp` 提到包装层做字段映射，以及节点退出时写 TUM。`types.hpp` 的 `POINT_CLOUD_REGISTER_POINT_STRUCT` 是 PCL 宏，包含的是 `pcl/point_cloud.h` 和 `pcl/point_types.h`，不是 ROS 头。`CMakeLists.txt` 与安装模板不查找、不链接 ROS 包。
- 测试源码只读、未执行：`tests/{config,map_directory,pipeline_finalization,pose_graph_finalization,voxelmap_io,tum,registration,pipeline_imu_boundary,wrapper_contract}_test.cpp` 里与目录、封存、地图导出、体素格式和配置字段有关的断言。`wrapper_contract_test.cpp` 用字符串读取包装层源码；包装层本身不在本次范围。
覆盖限制：
- 没有读 `external/`、`website/`、`.site-dist/`、`benchmarks/`、`docs/designs/`、`docs/robust-frontend/`、`docs/benchmarks/`、`scripts/`、`skill/`、`.github/`、`licenses/`、`README.zh.md`。`cfg/` 下 10 个 profile 没有逐行读。某个字段是否进入运行时，以 `src/common/config.cpp` 的字段表和 `isLegacyIgnored` 为准。既有 `docs/code-review/` 报告只当作线索，结论按当前代码重核。
- `docs/eskf_on_gal3.md` 和 `docs/occupancy_grid.md` 不存在。本类判断的是谁拥有估计、封存、导出和文件格式，不核对 Gal(3) 方程，也不假设还有一份生效的占据栅格契约。当前公开头里没有占据栅格类型。DESIGN 写明加载器忽略 `[pgo.occupancy]`。
- `src/backend/voxelmap.cpp` 里 `adjustInertial` 的数值迭代没有按公式重推。这里只确认它不调用 `GaussianVoxelMap::write/read`。
- 测试只读源码，未执行。
- 公开头的 sapphire 包含方向：
  - `common/*` 不包含 `frontend/`、`backend/`、`system/`。`config.hpp` 只包含 `cloud_ingest.hpp` 和 `types.hpp`。
  - `frontend/imu_init.hpp` 只包含 Eigen，不包含 sapphire 头。`ieskf.hpp` 包含 `common/types.hpp` 和 `common/utils.hpp`。`localmap.hpp` 只包含 `common/utils.hpp`。三者都不包含 `backend/` 或 `system/`。`registration.hpp` 包含 `ieskf.hpp`、`localmap.hpp`、`voxel_filter.hpp`，并前向声明 `RevisitExchange`、`LocalPlaneExchange`、`RevisitTarget`、`GaussianVoxelMap`，不包含 backend 头。
  - `backend/voxelmap.hpp`、`pose_graph.hpp` 只到 `common`。`archive.hpp` 包含 `voxelmap.hpp`。`submap.hpp` 包含同层的 `pose_graph.hpp`，用来声明 `PoseGraphStats`、`PoseGraphSnapshot`，并在 `build`/`update` 上使用那里前向声明的 `InertialFrame`。`pose_graph.hpp` 不包含 `submap.hpp`。
  - `system/pipeline.hpp` 包含 `pose_graph.hpp`、`imu_init.hpp`、`types.hpp`。没有更低层的公开头包含 `system/pipeline.hpp`。
  - 实现里跨目录的 sapphire 包含：`registration.cpp` 包含 `archive.hpp` 和 `common/utils.hpp`；`ieskf.cpp` 包含 `common/utils.hpp`；`pipeline.cpp` 包含 `config.hpp`、`voxelmap.hpp`、`registration.hpp`、`ring_buffer.hpp`；`pose_graph.cpp` 包含 `submap.hpp` 和 `archive.hpp`；`archive.cpp` 包含 `config.hpp`；`submap.cpp` 包含 `voxel_filter.hpp`、`archive.hpp`、`voxelmap.hpp`、`utils.hpp`；`voxelmap.cpp` 包含 `utils.hpp`。`config.cpp`、`voxel_filter.cpp`、`tum.cpp` 只包含本目录的库头。frontend 实现进入 backend 的只有 `registration.cpp` → `archive.hpp`。`pipeline.cpp` 作为公开入口包含 frontend 和 backend。其余是进入 `common`，或停在 backend 内部。没有 backend 实现包含 frontend 或 `system/`，也没有 common 实现包含更高层。
结果计数：确定缺陷 0，维护风险 0，待核实 0

No Findings

Scope and coverage:
- 范围是 `src/sapphire` 当前工作树上的职责和依赖方向。基线见摘要。
- 标准是：一个类型同时做算法、I/O、配置和生命周期，而且这种组合不是文档规定的入口职责；或者依赖方向违反 README、DESIGN、DATASET_REPLAY 里已经写明的规则。核心反向依赖 ROS 类型、发布或参数，也属于这里。`OdometryPipeline` 串起配准、`iEskf` 和异步子图，按 DESIGN 是公开入口。维护风险还要能指出下一次具体修改会改错哪一层。

Reviewed:
- 所有权在当前代码里是分开的。`OdometryPipeline` 在 `pushLidar` 里做扫描窗口、调用 `Registration::process`、读取滤波器状态、按关键帧条件提交 `InertialFrame`，并记录里程计样本。封存、回环边、ISAM2 更新和全局地图导出在 `PoseGraphBackend` 的工作线程里。`finishMapping()` 只转到 `PoseGraphBackend::finish()`。TUM 写出只在 `src/common/tum.cpp`，流水线不调用它。
- `Submap` 拥有 `gtsam::ISAM2`、待封存窗口、回环边和 `adjustInertial` 的调用。这和 DESIGN 里「`Submap` 拥有自己的 ISAM2」以及异步子图 bundle adjustment 一致。`Archive` 拥有 `blocks/`、`places/` 和地点光栅。`PoseGraphBackend` 拥有队列、工作线程、里程计样本、重力对齐后的公开坐标系，以及快照和全局地图请求。
- `sealWindow` 先得到同一个 `SealCandidate`，再 `archive_.write`、写入里程计因子、然后做回环。回环接受与否发生在写文件之后，不改这个 candidate 里的位姿，也不改下一窗锚点。锚点、因子和落盘几何来自同一次 `evaluate`。失败的边界证书在打包前退回原里程计，注释写明位姿和几何描述同一次扫描。
- 文件格式停在地图类型和 `Archive` 上。`GaussianVoxelMap::write/read` 序列化已经拟合的体素；`Archive::write/read` 负责路径和 `.gauss` 文件。`adjustInertial` 和 `iEskf` 不调用这两个函数。改字节布局时改的是 `write/read` 和 `tests/voxelmap_io_test.cpp`。地点光栅的原始 `uint16` 读写在 `Archive::Impl::save/hot`，估计器不读 `.bins`。
- 配置加载在 `src/common/config.cpp`，不包含 frontend 或 backend 头。`methodB.map_directory` 不从 TOML 读。空路径，以及已存在且非空的目录，由 `requireFreshMapDirectory` 拒绝；尚不存在的路径和已存在但为空的目录允许通过。`OdometryPipeline` 构造和 `Archive` 构造都调用它。frontend 公开头和 `ieskf.cpp` 没有文件流，也没有 ROS 类型；`localmap.hpp` 的 `std::cout` 不是文件流。backend 不包含 `ieskf.hpp`，不读取 `FilterPose` 或 `SysState`；它消费的是流水线填好的 `InertialFrame`。`ieskf.cpp` 包含 `common/utils.hpp`，方向是 frontend 进入 common。
- 查过并丢弃的边界：
  - `OdometryPipeline::Impl::pushLidar` 把配准、滤波器读出和关键帧提交写在一起。DESIGN 规定公开入口做这件串接。子图封存、地图导出、轨迹落盘和 TOML 校验不在这个函数里。改 `shouldSubmit` 的间距不会改 `iEskf::UpdateObserve`，也不会改 `Submap` 的 `max_frames`。
  - `GaussianVoxelMap` 的公开 `write/read`。格式函数和估计函数在同一个翻译单元，但估计函数不走这条 I/O。下次改存储格式不必改估计器。
  - `Archive` 同时做地点相关和光栅文件。头文件写明它保存封存体素图，并只为入围地点加载相关光栅。这是该类型自己的契约，不是把格式泄进估计器。
  - `Submap::sealWindow` 依次做 BA 候选、写归档、更新 ISAM2 和回环。回环阈值的下一次修改位于写文件之后，不改候选位姿，因此不会改写已经封存的几何，也不会改下一窗锚点。把这些步骤拆开，才会让「位姿和几何描述同一次扫描」需要靠别的约定维持。
  - `PoseGraphBackend` 同时持有队列、轨迹回放、重力公开坐标系和地图导出请求。求解器、回环边和 BA 在 `Submap`。重力基变换写在 `SubmapState::setCorrection`、`mapTrajectory` 和 `processRequests`，注释写明求解器和跟踪图保持工作坐标系。2026-11-04 架构审查里「同一个类做 GICP、占据栅格和 ISAM2」与当前代码不符：当前头文件没有占据栅格，回环和图在 `Submap`。
  - `registration.cpp` 包含 `archive.hpp`。公开的 `registration.hpp` 只前向声明交换类型，调用方可以不包含 `Archive`。DESIGN 没有写「frontend 的实现文件不得包含 backend」。流水线负责把 `revisitExchange()` 和 `localPlanes()` 交进去。
  - `submap.hpp` 包含同层 `pose_graph.hpp`。依赖停在 backend 内部，方向是子图头使用工人头里的结果类型；`pose_graph.hpp` 不反向包含 `submap.hpp`。没有更低层公开头包含 `system/pipeline.hpp`。
  - `PoseGraphBackend::Impl` 构造函数再次检查 `map_directory` 为空、`voxel_capacity < 2`、`max_range_m` 有限且非负、`map_range_m` 有限且为正。空路径与 `requireFreshMapDirectory` 一致；已存在且非空的目录不在这个构造函数里判断，由 `OdometryPipeline` 和 `Archive` 调用同一个函数拒绝。`voxel_capacity < 2` 与 `validateConfig` 一致，字段表的正整数还允许 1。`max_range_m` 和 `map_range_m` 与字段表的非负、正数规则一致。若以后只改其中一处导致谓词分叉，根因是重复谓词，留给 `04-duplication.md`。
  - `localmap.hpp` 包含 `<filesystem>` 和 `<iostream>`。头文件函数体没有使用 `std::filesystem`，有 `std::cout` 打印初始化信息。滚动地图没有文件 I/O，也没有 ROS 类型。多余包含和标准输出不是本类的职责问题。
  - `latestResult` 的注释写「PGO 关闭时 map 与 odom 相同」。实现始终用 `T_map_odom()` 做刚体修正，不读 `pgo.enabled`。DESIGN 写明 `pgo.enabled` 不是开关，代码按此执行。一条过时注释没有单独构成五环证据。
  - `types.hpp` 同时放传感器类型、结果类型和 `Config`。加载器在 `config.hpp` / `config.cpp`。DESIGN 的 Layout 目录名和磁盘不一致，框架规定这本身不是缺陷。没有看到下一次配置修改会因此改错估计器或归档格式。

Residual limitations:
- 见摘要的覆盖限制。没有把未读目录说成已审查。
- `voxelmap.cpp` 中 BA 迭代的数值正确性不在本类结论里。
