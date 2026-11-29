# 08 错误处理与对外契约

```text
Mode: Technical Debt Audit
Scope: src/sapphire 的配置加载、OdometryPipeline 的构造与 push、iEskf 与 Registration 的失败返回、子图封存与归档写文件、TUM 写出。追到调用方能读到的返回值、状态或计数。
Baseline: 当前工作树，HEAD 4440a52cb1ff93105fb203162e7f80e276c889bb。git status --short 不干净，只有 docs/designs/method-b-only-migration.md 被修改。该目录不是本次约束，库的 include/ 与 src/ 没有未提交改动。审查按这个工作树，没有改成 Mode A。
本类查过的文件：
- include/sapphire/common/config.hpp，src/common/config.cpp
- include/sapphire/common/types.hpp 的 ImuData、OdometryResult、OdomFrameSample、Config
- include/sapphire/common/tum.hpp，src/common/tum.cpp
- include/sapphire/common/cloud_ingest.hpp 的分类提交、时间字段枚举
- include/sapphire/common/voxel_filter.hpp，src/common/voxel_filter.cpp 的 preprocessLidar
- include/sapphire/common/ring_buffer.hpp 的满缓冲覆盖说明
- include/sapphire/system/pipeline.hpp，src/system/pipeline.cpp
- include/sapphire/frontend/registration.hpp，src/frontend/registration.cpp 的 process、initializeFilter、initializeMap、track、deskew、observe
- include/sapphire/frontend/ieskf.hpp，src/frontend/ieskf.cpp 的 SetInitialConditions、Predict、PredictTip、Update、UpdateObserve、StartTracking
- include/sapphire/frontend/imu_init.hpp
- include/sapphire/frontend/localmap.hpp 的 insert 容量淘汰
- include/sapphire/backend/pose_graph.hpp，src/backend/pose_graph.cpp
- include/sapphire/backend/submap.hpp，src/backend/submap.cpp 的 update、checkFrame、evaluate、sealWindow、globalMatch 的 catch
- include/sapphire/backend/archive.hpp，src/backend/archive.cpp 的构造、write、save、read、indexAndQuery
- include/sapphire/backend/voxelmap.hpp 的 BaStats，src/backend/voxelmap.cpp 的 insert 回滚、write、integrate、adjustInertial 的提前返回
- cfg/mid360.toml、cfg/nclt.toml、cfg/s3e_alpha.toml 全文；其余七份 profile 的表和键
- README.md、docs/DESIGN.md、docs/DATASET_REPLAY.md
查过的测试/调用点：
- 符号：loadConfig、validateConfig、rejectUnknownKeys、isLegacyIgnored、isRetiredOccupancy、requireFreshMapDirectory、pushImu、pushLidar、initialized、imuInitResult、gyroBias、accelBias、latestResult、finishMapping、addInertialFrame、dropped_frames、Archive::write、Submap::seal、saveMapTrajectory、LidarTimeSession::commit。
- gyroBias() 与 accelBias() 在 include/、src/、tests/ 里只有 pipeline.hpp 的声明和 pipeline.cpp 的定义。README.md 与 docs/DESIGN.md 没有这两次读数的契约。
- 测试源码：tests/config_test.cpp 的根 profile 期望、遗留键夹具、未知键拒绝，以及 testInvalidGravityRejected；tests/pipeline_imu_boundary_test.cpp；tests/pipeline_finalization_test.cpp 的 finish 断言；tests/pose_graph_finalization_test.cpp 的入队与 dropped_frames；tests/map_directory_test.cpp 的空路径和非空目录。只读，未执行。
覆盖限制：
- docs/eskf_on_gal3.md 和 docs/occupancy_grid.md 不存在。本类不核对 Gal(3) 方程，也不假设占据栅格契约。DESIGN 写明加载器忽略 [pgo.occupancy]。
- 十份 profile 的生效键都在字段表里：imu.gravity、odometry.voxel_size、odometry.crop_box、methodB 的五个运行时键、pgo.map_voxel_size、sensor.lidar 的五个时间键、extrinsics.T_imu_lidar、output 的两个路径键。mid360 省略 sensor.lidar，缺省保持 auto 和 0.5。这些键都有读取点。profile 里没有未知键，也没有 [imu.init]、methodB.enabled、methodB.map_directory、sensor.imu.accel_unit。
- 03 留给本类的 [imu.init] 已按当前代码重判，不收录。isLegacyIgnored 忽略整段 [imu.init]，loadConfig 仍要求 imu.gravity，Registration 读的是 config.imu.init.gravity_mag。缺 imu.gravity 会抛 missing required TOML field。这是 DESIGN 已写明的忽略，不是失败被当成成功。
- 与 04 交叉：methodB 数值谓词在加载和构造各写一遍，根因在 04。本文件只保留重力没有第二处校验。
- 不重复 03 的 only_residual 与 KNNHeap，04 的满窗条件、量程双写、协方差双写，05 的未调用函数和未读字段，06 的 finish 临界区、锁外 notify、重复 join。
- initialized() 变为 true 之后、第一次 track 返回 true 之前，gyroBias() 仍是成员初值零，滤波器的 bg_ 和 imuInitResult().gyro_bias 已是静止陀螺均值。pipeline.hpp 只把 gyroBias() 写成当前总 IMU 偏置，没有要求它与 imuInitResult().gyro_bias 或滤波器偏置一致。库内没有调用方读取它。不收录。
- pushImu 对非有限样本，以及缓冲非空时时间不大于末样本的样本，直接返回。返回类型是 void。initialized()、latestResult()、latestPropagatedResult() 和 dropped_frames 都不因这次返回而改变，因此和尚未初始化分不开。头文件只写了缓冲一个样本并唤醒正在等待覆盖的 pushLidar，没有要求这次拒绝必须单独可见。不收录。
- 没有逐行读 voxelmap 的阻尼迭代、localmap 的搜索表、cloud_ingest 的逐点解析，以及 tests 里除上列以外的文件。external/、website/、benchmarks/、docs/designs/、docs/robust-frontend/、docs/benchmarks/、tools/、scripts/、skill/、cmake/ 没有当作本类实现审。包装层没有当作本类实现审。
- 测试只读源码，未执行。
结果计数：确定缺陷 0，维护风险 1，待核实 0
```

## 维护风险

### B-RISK-001 · 重力正数校验只有加载器一处

- ID: B-RISK-001
- Severity: Medium
- Category: API boundary
- File/Line: src/sapphire/src/common/config.cpp:241-244, src/sapphire/src/common/config.cpp:352, src/sapphire/src/common/config.cpp:450-453, src/sapphire/src/common/config.cpp:486, src/sapphire/src/common/config.cpp:512-513, src/sapphire/include/sapphire/common/config.hpp:25-27, src/sapphire/src/system/pipeline.cpp:204-208, src/sapphire/src/backend/pose_graph.cpp:230-235, src/sapphire/src/frontend/registration.cpp:119, src/sapphire/src/frontend/registration.cpp:148-149, src/sapphire/src/frontend/registration.cpp:166-167, src/sapphire/src/frontend/ieskf.cpp:143-149, src/sapphire/tests/config_test.cpp:118-127
- Origin: not applicable
- Evidence: `kNumbers` 把 `imu.gravity` 写入 `imu.init.gravity_mag`，规则是 `NumberRule::Positive`。`requireFinitePositive` 对非有限或小于等于 0 的值抛出 `invalid_argument`。`validateSchema` 对字段表调用这条规则，`validateConfig` 调用 `validateSchema`，`loadConfig` 在返回前调用 `validateConfig`。`requiredNumber` 只要求该键存在并且是数字。`validateConfig` 是公开函数，库内唯一调用点是 `loadConfig`。`OdometryPipeline` 的构造函数不调用它：先做 `requireFreshMapDirectory`，再构造 `PoseGraphBackend`。后端构造只拒绝空的 `map_directory`、小于 2 的 `voxel_capacity`、非有限或小于 0 的 `max_range_m`、非有限或小于等于 0 的 `map_range_m`。`Registration` 把 `config.imu.init.gravity_mag` 存进 `gravity_`。初始化时参考重力是 `(0, 0, -gravity_)`，加速度计尺度是 `gravity_ / mean_accel_.norm()`。`SetInitialConditions` 把传入重力向量 z 分量的绝对值写入 `gravity_magnitude_`。与 04 交叉：04 记录的是构造函数里已经重复的 methodB 谓词；本条是重力这一个键没有第二处校验。`cfg/` 的十份 profile 都写了正的 `imu.gravity`。`testInvalidGravityRejected` 断言 `loadConfig` 拒绝 -9.80665。手写 `Config` 的管道测试使用默认 9.80665 或显式 9.8。
- Trigger: 下一次只把 `kNumbers` 里 `imu.gravity` 的 `NumberRule::Positive` 改成 `None`，或者只删掉 `loadConfig` 对 `validateConfig` 的调用，同时 profile 或调用方给出非有限或小于等于 0 的 `imu.gravity`。
- Impact: 这次修改之后，`loadConfig` 接受该值，`OdometryPipeline` 构造仍返回。`Registration` 用该数做加速度计尺度，并把参考重力的 z 分量写成它的相反数。负值得到负尺度，参考重力指向正 Z；滤波器保存的重力大小是这个 z 分量的绝对值。零得到零尺度和零参考重力。手写 `Config` 在当前构造函数里已经会这样使用非正 `gravity_mag`；库内现有调用传入的都是正数，所以现在没有走到这条尺度。TOML 路径上的拒绝目前由 `loadConfig` 抛出，测试锁住的是负数文件。
- Recommendation: 保持 `loadConfig` 对正重力的拒绝。若构造函数继续充当配置入口，重力的正数条件和现有 methodB 条件要在同一次失败里可见，不要只留下加载器里的一处。
- Confidence: High
