# 09 坐标系、时间、外参、数值约定

```text
Mode: Technical Debt Audit
Scope: src/sapphire 的 frontend、common、backend、system 中，位姿帧、点云帧、外参、点时间、IMU 初值与 TUM 数值约定的生产者到消费者
Baseline: 当前工作树，HEAD 4440a52cb1ff93105fb203162e7f80e276c889bb；git status --short 为 "M docs/designs/method-b-only-migration.md"。该改动不在本类范围，docs/designs 也不是现行约束
本类查过的文件：
- 文档：README.md，docs/DESIGN.md，docs/DATASET_REPLAY.md。docs/eskf_on_gal3.md 与 docs/occupancy_grid.md 不存在
- 公开头：include/sapphire/system/pipeline.hpp，include/sapphire/frontend/{ieskf,imu_init,registration,localmap}.hpp，include/sapphire/backend/{pose_graph,submap,archive,voxelmap}.hpp，include/sapphire/common/{types,tum,config,cloud_ingest,voxel_filter}.hpp。localmap.hpp 没有位姿、时间或外参符号
- 实现：src/system/pipeline.cpp，src/frontend/{ieskf,registration}.cpp，src/backend/{pose_graph,submap,voxelmap,archive}.cpp，src/common/{tum,config,voxel_filter}.cpp
查过的测试/调用点：
- 调用：applyGlobalCorrection、recordOdometrySample、mapTrajectory、T_map_odom、setLiveCorrection、setCorrection、globalFromOdom、latestResult、latestDeskewed、latestPropagatedResult、deskew、initializeFilter、SetInitialConditions、SetX、Predict、PredictTip、Update、integrate、adjustInertial、sealWindow、optimizedFrames、pack、alignPlanes、alignGravityPlanes、indexAndQuery、publishRevisit、verifyRevisit、writeTumTrajectory、LidarTimeSession::commit、classifyTime、preprocessLidar
- 测试源码：tests/tum_test.cpp 的 xyzw 顺序和非递增时间戳跳过；tests/config_test.cpp 的外参四元数归一与 imu.gravity；tests/cloud_ingest_test.cpp 的分类成功、失败和 commit 拒绝；tests/pose_graph_finalization_test.cpp 与 tests/pipeline_finalization_test.cpp 只检查轨迹可读和有限，不比较区间外样本与最近关键帧校正。只读，未执行
覆盖限制：
- 没有 eskf_on_gal3.md。误差状态的符号、右雅可比和 Gal(3) 残差方向没有方程可对，这些不下结论。占据栅格文档不存在；DESIGN 写明加载器忽略 [pgo.occupancy]，本类不设栅格帧契约
- 包装层的 launch 时间偏移、话题和 TF 未读。核心不在 ingest 之后再加时间偏移。src/sapphire 里没有生产代码在 LidarTimeSession::commit 之后调用 pushLidar，因此 Commit::accept 是否挡住入口这一跳未核对
- include/sapphire/common/ring_buffer.hpp、localmap.hpp 的搜索展开、external/、website/、benchmarks/、docs/designs/、docs/robust-frontend/、tools/、scripts/、skill/、.github/ 和 cfg/ 的逐份 profile 没有当帧链来审。cfg 的外参、重力和时间键通过 loadConfig 的读取点核对
- 不重复 03 的 only_residual 与 KNNHeap，04 的满窗条件、量程双写、协方差双写，05 的未调用函数和未读字段，06 的 finish 临界区、锁外 notify、重复 join，08 的 gyroBias()、被拒绝 IMU 和 imu.gravity 只在 loadConfig 拒绝
结果计数：确定缺陷 0，维护风险 0，待核实 1
```

## 待核实

### B-VERIFY-001 · 区间外校正与头文件公式

- ID: B-VERIFY-001
- Severity: Medium
- Category: frames
- File/Line: src/sapphire/include/sapphire/backend/pose_graph.hpp:47-49,67-73；src/sapphire/src/backend/pose_graph.cpp:49-72,87-97,170-178；src/sapphire/include/sapphire/frontend/registration.hpp:61；src/sapphire/src/frontend/registration.cpp:541-542,556；src/sapphire/src/system/pipeline.cpp:134,232-238,241-263；src/sapphire/src/common/tum.cpp:31-33；src/sapphire/docs/DESIGN.md:20；src/sapphire/README.md:11；src/sapphire/docs/DATASET_REPLAY.md:15
- Origin: not applicable
- Evidence: 头文件 47–49 行写 live pose 使用最近关键帧的刚性 map-from-odom。67–69 行写尚未优化的样本使用 `T_map_odom()`，且该值是同一公式作用在最近已优化关键帧上。实现里 `T_map_odom()` 返回 `map_from_graph * graph_from_odom`。`graph_from_odom` 只在 `setCorrection` 被赋值；唯一生产调用是 `publishLiveCorrection(registration_.globalFromOdom())`。`global_from_odom_` 初值是单位阵，只在 `verifyRevisit` 成功时写成 `target.global_from_target * local_from_odom`。`publish()` 把 `optimized_pose * odom_poses_[i].inverse()` 存进关键帧 `correction`，不写回 `graph_from_odom`。`mapTrajectory` 仅在 `keyframes[next].stamp <= sample.stamp <= keyframes.back().stamp` 时改用该 `correction`，区间外保留 `graph_from_odom`，两边再左乘 `map_from_graph`。所以区间外样本用的就是实现返回的 `T_map_odom()`，不是头文件写的最近关键帧公式。这两句注释对应更早的赋值：当时 `updateCorrection` 把最近一帧的 `optimized_pose * T_odom_lidar^{-1}` 写入 `T_map_odom_`，区间外样本读的就是这个量。当前 `publish()` 不再写 `graph_from_odom`。`latestResult`、`latestPropagatedResult` 和 `latestDeskewed` 都调用 `T_map_odom()`，库内没有第二处按最近关键帧公式计算。`writeTumTrajectory` 只读已经得到的 `T_map_lidar`。同文件 63–64 行注释只说明重力对齐是工作帧上的一次基变换。`types.hpp` 84–86 行只写区间内样本用各自关键帧的 `T_map_i * T_odom_i^{-1} * T_odom`。`pipeline.hpp` 64–65 行只写历史跟随各样本的关键帧。`DESIGN.md` 第 20 行只要求 `finishMapping()` 返回后读 `mapTrajectory()`。`README.md` 第 11 行只要求读最终轨迹或地图之前调用 `finishMapping()`。`DATASET_REPLAY.md` 第 15 行只要求节点正常退出且 `finishMapping()` 返回后写 TUM。这三处都没有选定区间外变换。
- Trigger: 已发布至少一帧优化关键帧，且里程计样本的时间戳小于第一帧关键帧或大于最后一帧关键帧。这时头文件公式和 `graph_from_odom` 不是同一个存储量。跟踪成功的扫描都会 `recordOdometrySample`，只有 `shouldSubmit` 通过的扫描才成为关键帧，所以最后一帧关键帧之后可以仍有样本。`finishMapping` 封存已排队关键帧后，这些样本仍走区间外分支。`latestResult` 不看样本是否落在优化区间。
- Impact: 缺的是头文件注释与实现是否构成公开契约。实现自身前后一致：区间外样本、`latestResult`、`latestPropagatedResult` 和 `latestDeskewed` 都乘 `map_from_graph * graph_from_odom`，没有消费者按头文件公式另算。DESIGN、README 和 DATASET_REPLAY 都没有选定哪一个。因此不能把区间外 TUM 样本或 live pose 记成已经算错。看过的 `pose_graph_finalization_test.cpp` 和 `pipeline_finalization_test.cpp` 只要求轨迹可读、位姿有限，没有比较这两个变换。
- Recommendation: 保持已经对上的区间内帧语义，也保持区间外样本和 live pose 现在共用的 `graph_from_odom`。先确定头文件那句是否仍是公开契约。确定之前不要按注释改轨迹。
- Confidence: Low

区间内这条乘积是对上的，不放进本条。关键帧样本的 `T_odom_lidar` 是 `T_odom_imu * T_imu_lidar`，`odom_poses_[i]` 是入队时的同一 `T_odom_imu`。`correction * T_odom_lidar` 消去 `T_odom_imu` 后是优化 IMU 位姿乘一次外参，再左乘 `map_from_graph`。`processRequests` 里快照对优化 IMU 位姿右乘的是同一个 `T_imu_lidar`。

追完且两端一致的链：

1. 里程计位姿、区间内地图位姿和 TUM 的乘法。`pushLidar` 在跟踪成功后用 `imuPose` 得到 `T_odom_imu`，再右乘 `T_imu_lidar` 得到 `OdomFrameSample::T_odom_lidar`，交给 `recordOdometrySample`。`mapTrajectory` 对落在已优化关键帧时间范围内的样本使用 `optimized_pose * odom_poses_[i].inverse()`，再左乘 `map_from_graph`，最后乘 `T_odom_lidar`。`writeTumTrajectory` 读的是 `MapTrajectorySample::T_map_lidar`。关键帧样本上，这个结果等于 `map_from_graph * T_opt_imu * T_imu_lidar`。区间外分支、`latestResult`、`latestPropagatedResult` 和 `latestDeskewed` 使用的都是实现里的 `T_map_odom()`。见上面的待核实：这不是已经算错，也还不能记成与最近关键帧校正一致。

2. 雷达点到地图帧，外参一次。配置把 `extrinsics.T_imu_lidar` 的旋转和平移装进同一个等距矩阵。`deskew` 先把原始点用这份矩阵变到 IMU 系，再用滤波器位姿补偿到扫描末时刻的 IMU 系。`initializeMap` 用 `initial_pose_ * lidar_to_imu_` 写入滚动地图，`initial_pose_` 来自 `GetSE3()`，是滤波器的 IMU 位姿。关键帧保存的是这份 IMU 系点云和 `T_odom_imu`。`latestDeskewed` 用 `T_map_odom * T_odom_imu` 变换点云，不再乘外参。`pack` 和 `addLidarFactors` 用关键帧的 IMU 位姿变换同一份点云。快照只在位姿上右乘一次 `T_imu_lidar`。点云路径和位姿路径各用一次，没有叠乘。

3. 点时间。`classifyTime` 用 `unitToSeconds` 把跨度换到秒；相对时间是 header 加上点时间，绝对时间不加 header。`LidarTimeSession::commit` 在 `time.ok` 为假时 `accept` 保持假并返回。库内 `deskew` 只出现在 `pushLidar` 已经调用 `preprocessLidar` 之后：非有限时间戳被丢掉，空云在 `registration_.process` 之前返回。`pushLidar` 用点时间的最大值做扫描结束时刻，并按同一时刻切 IMU。`deskew` 用同一次 `Predict` 产生的 `DynamicState::time` 对 `point.timestamp` 插值。分类失败的拒绝信号本身不调用 `deskew`。调用方是否遵守 `accept`，见覆盖限制，包装层未打开。

4. 静止 IMU 初值。`initializeFilter` 用陀螺均值做 `bg`，加速度偏置写零，尺度是 `imu.gravity / 加速度均值范数`，重力方向由 `-加速度均值` 对齐到 `(0, 0, -imu.gravity)` 并去掉偏航。`imu.gravity` 经 `loadConfig` 写入 `imu.init.gravity_mag`；`[imu.init]` 和 `sensor.imu` 在遗留键里被忽略，不进入尺度。`SetInitialConditions` 保存这份 `bg`、`ba`、尺度和重力。随后的 `SetX` 写回 `GetSysState()` 里的同一 `bg`、`ba`，不改 `g_` 和 `imu_scale_`。`Predict` 与 `PredictTip` 使用 `imu_scale_ * acc - ba_` 和 `gyro - bg_`，并把 `g_` 加在世界系。`adjustInertial` 的 `integrate` 对同一段 IMU 使用帧上的尺度、陀螺偏置和加计偏置；它写回速度和两套偏置，不写重力。残差里的重力来自 `frames.front().nav.gravity`。每一帧的 `nav.gravity` 都是第一帧关键帧时锁存的 `GetGravity()`。DESIGN 写明的守卫是静止前缀、由 `imu.gravity` 和加速度均值估计尺度、不读 `[imu.init]`、不读 `sensor.imu.accel_unit`。数据流与此一致。没有 `eskf_on_gal3.md`，这里不对误差状态方程作对错判断。

5. 四元数和有限性。`imuPose` 在写入里程计样本之前把滤波器旋转归一成旋转矩阵。`writeTumTrajectory` 按 `qx qy qz qw` 写出该矩阵对应的四元数，不再归一；非有限位姿或时间戳不严格递增的样本计入 `skipped`，不写入文件。`tests/tum_test.cpp` 核对了 xyzw 顺序和非递增时间戳被跳过。

6. 封存位姿、里程计因子和回环边。`sealWindow` 的锚点是同一次 `evaluate` 得到的 `poses.front()`，并原样存进 `SealedSubmap::anchor`。窗口内的局部位姿是 `start.inverse() * poses[i]`。未压缩窗口的里程计 `BetweenFactor` 使用相邻的同一组 `poses`。接到下一锚点的测量使用上一窗保存的边界位姿和下一窗封存时的 `start`，这两个数就是各自窗的锚点。`pack` 把点变到 `poses.front()` 的锚点系。局部回环和全局回环的 `BetweenFactor` 连接的是这两个子图锚点变量。局部测量来自 `alignPlanes` 在锚点系点云上的结果，约束方向是 `T_old^{-1} * T_id`。全局测量从 `indexAndQuery` 用同一对封存锚点作出的 `track_old.inverse() * track_new` 出发，再由 `alignGravityPlanes` 在同一对锚点上细化，因子方向同样是 `T_target^{-1} * T_source`。`publish` 用 `optimized_pose * odom_poses_[i].inverse()` 作为该帧的轨迹校正；`odom_poses_` 按处理顺序保存入队时的里程计位姿，`optimizedFrames` 只发布已经封存的帧，多出来的重叠帧不进入这次校正。

另外两条线索打开代码后仍然丢弃：

- `Predict` 里 `F_W` 第 299–300 行的注释把 `ba` 和 `bg` 写反了。状态注释是 `R p v bg ba g`。`Q_` 的对角是陀螺噪声、加计噪声、陀螺偏置噪声、加计偏置噪声。`F_W` 的 `(9, 6)` 把陀螺偏置噪声送进状态的 9:12，`(12, 9)` 把加计偏置噪声送进 12:15。`Update` 用 `dx_` 的 9:12 更新 `bg_`、12:15 更新 `ba_`。`F_X` 的 `(0, 9)` 耦合到旋转，`(6, 12)` 耦合到速度。注释与下标相反，下标与 `Update`、`UpdateObserve` 的读写一致。注释没有进入轨迹、地图或拒绝行为。

- `FilterRotation::Exp(角速度, dt)` 的阈值是 `1e-12`，`bundleRotationExp(角速度, dt)` 的阈值是 `1e-7`。前者用于 `Predict` 和 `PredictTip`，输入是当前偏置补偿后的浮点中值角速度。后者只用于 `BundlePreintegration::add_imu`，输入是区间起点偏置补偿后的双精度插值角速度。没有调用把同一个角速度向量同时送进这两处，也没有把这两个增量写进同一条位姿或同一条残差。阈值不同本身不构成缺陷。

残留限制：测试只读源码，未执行。缺 `eskf_on_gal3.md`，所以没有把滤波器误差状态或后端预积分写成对错。`BundleState` 的 `9.8` 默认参数没有被 `adjustInertial` 调用；实际重力是帧上的 `nav.gravity`。`Commit::accept` 到 `pushLidar` 的生产调用不在本树。
