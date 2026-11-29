# 06 所有权、生命周期、并发和关闭

```text
Mode: Technical Debt Audit
Scope: src/sapphire 的构造、交付、回调、队列、共享状态、锁、关闭、join 和析构。打开了 OdometryPipeline、PoseGraphBackend 工作线程、MapExchange、Registration、子图封存、体素图 BA 线程、RingBuffer、iEskf 观测回调、LocalMap 和体素滤波的 OpenMP。
Baseline: 当前工作树，HEAD 4440a52cb1ff93105fb203162e7f80e276c889bb。git status --short 不干净，只有 docs/designs/method-b-only-migration.md 被修改。该目录不是本次约束，库的 include/ 与 src/ 没有未提交改动。审查按这个工作树，没有改成 Mode A。
本类查过的文件：
- include/sapphire/system/pipeline.hpp，src/system/pipeline.cpp
- include/sapphire/backend/pose_graph.hpp，src/backend/pose_graph.cpp
- include/sapphire/backend/archive.hpp，src/backend/archive.cpp 的 publishRevisit
- include/sapphire/backend/submap.hpp，src/backend/submap.cpp 的 update、seal、updateLocalPlanes、hot、match、publishRevisit、globalMatch
- include/sapphire/backend/voxelmap.hpp，src/backend/voxelmap.cpp 的 IndexMemory、insert、lookup、adjustInertial、divide_thread、only_residual 的线程创建和 join
- include/sapphire/frontend/registration.hpp，src/frontend/registration.cpp 的 process、deskew、observe、updateRevisit、verifyRevisit
- include/sapphire/frontend/ieskf.hpp，src/frontend/ieskf.cpp 的 UpdateObserve 和 PredictTip
- include/sapphire/frontend/localmap.hpp 的 insert 与 getTopK
- include/sapphire/common/ring_buffer.hpp，include/sapphire/common/types.hpp 的 InertialFrame
- src/common/voxel_filter.cpp 的 OpenMP 循环
- external/tsl/robin_hash.h 的 const find，只确认并发只读不改桶
查过的测试/调用点：
- 符号：std::thread、std::async、detach、join、mutex、condition_variable、atomic、shared_ptr、unique_ptr、MapExchange、read_only、releaseCandidate、setActive、RingBuffer、tbb::parallel_for、omp parallel for。全库 *.hpp/*.cpp 没有 std::async 和 detach。
- 调用：pushImu、pushLidar、finishMapping、addInertialFrame、addFrame、finish、workerLoop、recordOdometrySample、setLiveCorrection、mapTrajectory、requestSnapshot、requestGlobalMap。
- 测试源码：tests/pipeline_finalization_test.cpp、tests/pose_graph_finalization_test.cpp、tests/registration_test.cpp 的回访夹具、tests/ring_buffer_test.cpp、tests/pipeline_imu_boundary_test.cpp、tests/map_directory_test.cpp 的线程计数。只读，未执行。
覆盖限制：
- eskf_on_gal3.md 和 occupancy_grid.md 不存在。本类不依赖估计器方程或占据栅格契约。
- DESIGN 和 DATASET_REPLAY 的结束约定是：传感器停止后先 finishMapping()，它请求最终快照和全局地图，排空已排队帧，封存打开的子图，然后返回。kill -9 不写轨迹是回放约定，不是核心缺陷。
- 不重复 03 的 only_residual 与 KNNHeap，04 的满窗条件、量程双写、协方差双写，05 的未调用函数和未使用字段。BA 线程只核对其 join 和分区是否叠写。
- 队列满时 addFrame 返回 false，pipeline 不调用 rememberKeyframe，dropped_frames 会增加，poseGraphSnapshot().stats 能读到这个计数。这是可见的拒绝，不是调用方看不见的丢帧。
- src/common/config.cpp、src/common/tum.cpp、cfg/、cmake/、external/ 其余部分、website/、benchmarks/、docs/designs/、docs/benchmarks/、tools/、scripts/ 没有当作本类实现逐行审。符号搜索没有在 config.cpp 和 tum.cpp 里命中线程、互斥或原子。
- 测试只读源码，未执行，也没有跑线程消毒器。
- 同一线程在 `pushLidar` 返回之后调用 `finishMapping`：`tail_` 的 release 先于 `stop_` 的 release。工作线程退出前要先 acquire 到 `stop_` 为真，再由 `hasFrames()` acquire 读 `tail_`。这时能看见已经入队的帧，本轮不退出，下一轮 `processFrames` 取走它。`drain` 只封存和发布请求，不从队列取帧。公开约定是最后一次传感器回调结束之后再 `finish`（`pose_graph.hpp` 的 `finish` 注释，DESIGN 第 6 步）。并发 `pushLidar` 与 `finish` 不在该约定里。为核对调用顺序，读了包装层关闭路径：两侧都先停止回调，再等到已进入的回调返回，然后才 `finishMapping`。包装层本身不记缺陷。
- 同一线程第二次 `finish`：`join` 返回后 `joinable()` 为假，跳过 `join`，并再次抛出已经保存的异常。头文件写的是成功返回之后可以再调用。`tests/pose_graph_finalization_test.cpp` 和 `tests/pipeline_finalization_test.cpp` 都是前后相继的两次调用。没有公开约定或调用点让两个线程同时进入 `finish`。
结果计数：确定缺陷 0，维护风险 0，待核实 0。审计当时维护风险为 1。B-RISK-001 已在 018ee81 关闭，不再计入。
```

## 维护风险

没有留下的维护风险。

## 已关闭

### B-RISK-001 · 去掉超时后，丢掉的 finish 通知会让 join 停住

- ID: B-RISK-001
- Severity: High
- Category: concurrency
- File/Line: src/sapphire/src/backend/pose_graph.cpp:255-256, src/sapphire/src/backend/pose_graph.cpp:266, src/sapphire/src/backend/pose_graph.cpp:287, src/sapphire/src/backend/pose_graph.cpp:291, src/sapphire/src/backend/pose_graph.cpp:303-309
- Origin: not applicable
- Evidence: `finish` 在 `stop_.store(true, release)` 之后调用 `wake_cv_.notify_all()`。`addInertialFrame` 在 `addFrame` 的 `tail_.store(release)` 之后调用 `notify_one()`。`requestSnapshot` 和 `requestGlobalMap` 在对应请求的 release 置位之后调用 `notify_one()`。这四处都不持有 `wake_mutex_`。工作线程在持有 `wake_mutex_` 时调用 `wait_for`，时限 1 毫秒。谓词是 `stop_`、`hasFrames()` 或 `hasRequests()`，进入等待前在这把锁下求值。谓词为假之后、线程进入等待之前发出的通知没有人在等；通知方不拿这把锁，所以进不了与这次等待的先后关系。`wait_for` 的返回值被忽略。超时返回前谓词会再执行一次，其中再次以 acquire 读 `stop_`；返回后循环调用 `processFrames()`，再读 `stop_` 和 `hasFrames()`。因此现在丢掉一次唤醒，这次等待最多 1 毫秒返回后仍会看到已经发布的 `tail_`、请求或 `stop_`。队列内容的可见性来自 `tail_` 的 release 和消费者的 acquire，不依赖这次通知。`tests/pipeline_finalization_test.cpp` 和 `tests/pose_graph_finalization_test.cpp` 只在提交返回后调用 `finish`，没有替换 `wait_for`，也没有覆盖通知落在谓词和等待之间的窗口。
- Trigger: 下一次把 `wait_for` 改成不带超时的 `wait`，同时这四处通知仍然不持有 `wake_mutex_`。
- Impact: 工作线程停在不带超时的 `wait` 上。若丢掉的是 `finish` 在 `stop_` 置位之后的 `notify_all`，此后 `finish` 不再发通知，`join` 不返回，循环到不了 `drain`。关闭时的封存不执行，封存之后的最终快照和全局地图也不发布。当前 `wait_for` 最多 1 毫秒就返回，循环再读 `stop_` 和 `hasFrames()`，`finish` 的 `join` 仍能返回。
- Recommendation: 改变队列、请求或 `stop_` 的线程在持有 `wake_mutex_` 时通知，谓词继续看这三项。保留现在的排空和 `join`。
- Confidence: High
- Closed-by: 018ee81
- Resolution: `finish` 在 `wake_mutex_` 内把 `stop_` 写成真，解锁后 `notify_all`。`addInertialFrame`、`requestSnapshot`、`requestGlobalMap` 经 `wakeIf` 在同一把锁内更新谓词，解锁后才 `notify_one`。工作线程改为带谓词的 `wait`，不再使用 1 毫秒 `wait_for`。谓词仍是 `stop_`、`hasFrames()` 和 `hasRequests()`。`drain` 与 `join` 保留。关闭后的位置是 `src/backend/pose_graph.cpp` 的 254–258、263–266、284–290、297–306、313–319 行。`sapphire_pose_graph_finalization_test` 与 `sapphire_pipeline_finalization_test` 在 `sapphire_ros_dev` 的 Release 构建上通过。
