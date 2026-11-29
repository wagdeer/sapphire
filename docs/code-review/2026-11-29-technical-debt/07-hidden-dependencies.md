# 07 隐式依赖

```text
Mode: Technical Debt Audit
Scope: src/sapphire 的 include/sapphire 与 src 中，全局、单例、函数内文件/时钟/环境变量、线程局部状态，以及未进入公开参数的进程级配置。frontend、common、backend、system 均按符号检索并打开命中。配置加载、轨迹写出、地图目录、体素下采样和 finishMapping 路径只核对其输入是否来自参数或已写明配置。
Baseline: 当前工作树。git rev-parse HEAD = 4440a52cb1ff93105fb203162e7f80e276c889bb。git status --short 不干净，仅有 docs/designs/method-b-only-migration.md 被修改。该文件属于 docs/designs，本框架未把它核定为现行约束，本类未读、未引用。
本类查过的文件：
- 公开头：include/sapphire/common/{config,types,tum,voxel_filter,cloud_ingest,ring_buffer}.hpp，frontend/{registration,ieskf,imu_init,localmap}.hpp，backend/{submap,voxelmap,archive,pose_graph}.hpp，system/pipeline.hpp。utils.hpp 只按常量与搜索命中核对，没有逐行通读查表数据。
- 实现：src/common/{config,tum,voxel_filter}.cpp，src/frontend/{registration,ieskf}.cpp，src/backend/{submap,voxelmap,archive,pose_graph}.cpp，src/system/pipeline.cpp。voxelmap.cpp 与 submap.cpp 的中段按重力、线程划分、时钟和容器迭代打开；不是逐行重审估计器公式。
- 构建入口：CMakeLists.txt 中与本类有关的依赖和编译定义。cfg/ 只核对 trajectory_dir 是否写在调用方传入的 TOML 里。
- external/tsl/robin_hood.h 只打开计数宏开关。库代码 include 了该头。计数宏未定义，进程级 Counts 不参与编译。其余 external 实现未审。
查过的测试/调用点：
- 读了源码，未执行。打开 tests/voxel_filter_test.cpp 的并行重复比较，以及 tests/registration_test.cpp 的调用入口。其余测试按 temp_directory_path、steady_clock、loadConfig、map_directory、LidarTimeSession 检索。
- 调用点：deterministicVoxelDownsample 的库内调用在 Submap::globalMap；omp_get_max_threads 与 omp_in_parallel 只出现在 voxel_filter.cpp；tbb::parallel_for 只出现在 registration.cpp 的 initializeMap、deskew、observe；spdlog::default_logger_raw 只包住 debug 格式化；Archive 的 blocks/ 与 places/ 来自构造参数；loadConfig、requireFreshMapDirectory、trajectoryOutputPath、writeTumTrajectory 的路径都来自参数或 Config。
覆盖限制：
- 缺失文档：docs/eskf_on_gal3.md 与 docs/occupancy_grid.md 不存在。本类不依赖 Gal(3) 方程或占据栅格契约，没有据此补约束。
- 未读、未当作库实现：website/、.site-dist/、benchmarks/、docs/benchmarks/、docs/designs/、docs/robust-frontend/、tools/、scripts/、skill/、.github/，以及 sapphire_ros1、sapphire_ros2。已安装的 small_gicp、GTSAM、Eigen、TBB、PCL、spdlog、OpenMP 运行库和 toml++ 的内部没有打开。
- 同目录 01 到 06 只用来避免把已归类根因再写一遍，不采信其结论。03 的 only_residual 与 KNNHeap、04 的满窗条件与两处双写、05 的未调用符号和未读 Pgo 字段、06 的 finish 临界区、锁外 notify 和重复 finish 的 join，根因都不在隐式依赖，本文件不收录。
- 搜过且在 include/sapphire 与 src 中没有命中的模式：Singleton、instance()、thread_local、getenv、std::getenv、random_device、std::mt19937、rand、srand、system_clock、high_resolution_clock、gettimeofday、clock_gettime、filesystem::current_path、HOME、std::once_flag、call_once、omp_set、tbb::global_control、函数局部的可变 static、命名空间作用域的可变对象。cloud_ingest.hpp 有函数内 static const 查找表，voxelmap.cpp 匿名命名空间有 const 矩阵，二者都不可变。
- 打开后丢弃、因指不出下一次调用的可观察差异：OpenMP 最大线程数被体素下采样的全序排序和串行归约挡住；initializeMap 与 deskew 按点下标写入。observe 的海森在 double 中按线程局部累加，再按线程局部容器的迭代顺序相加，然后转成 float；逐点掩码和平面按点下标写入，matches_ 是整数相加，仍然指不出 float 位或轨迹因此改变。submap 的 steady_clock 只累加 isam_odometry_ms，该字段不参与接受或封存判断。kImuCoverageWait 是公开头写明的墙钟等待，单线程调用方先推入覆盖扫描末端的 IMU 时谓词已经成立。spdlog 默认日志器的 should_log 只包住 debug 格式化，估计状态在这些分支之外更新；日志库存在本身不收录。map_directory、TOML 和 finishMapping 仍按 README 与 DESIGN：目录由调用方在 loadConfig 之后设置，空路径和已存在且非空的目录拒绝，finish() 先请求快照和全局地图再等待工作线程。LidarTimeSession 的锁定留在对象内并出现在 Commit，新对象从未锁定开始。BundleState 的 9.8 默认参数只在没有调用点的转换构造函数上；adjustInertial 使用默认构造后写入帧上的 nav.gravity。iEskf 的 9.8 成员初值和默认参数在跟踪前被 SetInitialConditions 用配置里的 imu.gravity 覆盖，四参数构造没有库内调用点。divide_thread 固定切成至多 5 段并按线程下标相加，相邻段共用截断后的同一边界，不读取线程数或环境变量。LocalMap 的 std::cout 只打印。resetMap 把对象内跳过计数设为 10，src 中没有调用点，新对象不跳过。
结果计数：确定缺陷 0，维护风险 0，待核实 0
```

No Findings

查过的文件、调用点和测试见上面的摘要。库代码里没有找到这样的状态：它不在公开参数或已写明配置里，当前调用会因此改变轨迹、地图或拒绝行为，或者下一次构造或下一次测试会读到残留结果。

残留限制：

- 测试只读源码，未执行。体素下采样的重复性断言没有比较不同的 `OMP_NUM_THREADS`。
- 没有打开已安装的 TBB、OpenMP 和 small_gicp 实现，因此没有把它们的调度器写成 Sapphire 的进程级契约，也没有把未观察到的数值差异写成条目。
- `docs/eskf_on_gal3.md` 与 `docs/occupancy_grid.md` 仍缺失。本类没有用它们判断隐式依赖。
