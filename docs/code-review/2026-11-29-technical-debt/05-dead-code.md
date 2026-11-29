# 05 死代码和不可达路径

Mode: Technical Debt Audit
Scope: `src/sapphire` 的 `include/sapphire/`、`src/`、`tests/`、`CMakeLists.txt`。为判断安装头是否被包装层按名引用，在 `src/sapphire_ros1` 和 `src/sapphire_ros2` 全树搜符号名，不审包装层逻辑。
Baseline: 当前工作树，HEAD `4440a52cb1ff93105fb203162e7f80e276c889bb`。`git status --short` 为 ` M docs/designs/method-b-only-migration.md`。该改动不在本类审查的库代码里。第一轮复核和本轮都在 `src/sapphire` 上执行了 `git rev-parse HEAD` 和 `git status --short`，结果与上述一致。
本类查过的文件：
- 公开头：`include/sapphire/common/types.hpp`，`include/sapphire/frontend/{ieskf,localmap,registration}.hpp`。
- 实现：`src/backend/voxelmap.cpp` 的匿名命名空间、`adjustInertial` 及其调用点；`src/common/config.cpp` 的忽略列表、字段表和 `loadConfig`；`src/frontend/registration.cpp` 的 `map_` 调用；`src/backend/pose_graph.cpp` 对 `pgo.map_voxel_size` 的读取。
- 构建：`CMakeLists.txt` 的静态库源文件列表和 `install(DIRECTORY include/)`。
- 测试源码：`tests/config_test.cpp` 的 `expectMethodBRuntime` 和 `testLegacyFrontendKeysStayIgnored`。其余 `tests/*.cpp` 按符号检索，没有逐行通读。
查过的测试/调用点：
- 符号：`give_evaluate`、`give_evaluate_g`、`merge`、`add_imu`、`BundleState::operator+=`、`BundleState::operator-`、`BundleState::operator=`、`PointCluster::operator+=`、`PointCluster::operator-=`、`Config::Pgo` 各字段、`isLegacyIgnored`、`kPgoLegacy`、`LocalMap` 的 `Scalar`、`insert`、`getTopK`、`getTopK_VN`、`getMap`、`resetMap`、`printInfo`、`clear`、`decrease_max_group`、`reset_max_group`、`RegistrationConfig`、`NavigationState`、`iEskf::STATE_DOF`。
- 库内检索：`src/sapphire` 下 `*.{hpp,cpp,h,cc,cxx,cmake,txt,in}`，并对上述稀有符号在排除 `external/` 后的全树再搜了一次。`give_evaluate_g`、`merge`、`BundleState::operator+=`、`BundleState::operator-`、`PointCluster::operator-=` 只有定义。`give_evaluate` 的调用在 `voxelmap.cpp:903` 和 `:945`。`PointCluster::operator+=` 的调用在 `:832` 和 `:1103`。
- 包装仓库检索：`src/sapphire_ros1` 和 `src/sapphire_ros2` 的全部文件。上述安装头符号和 `give_evaluate_g` 均无匹配。
覆盖限制：
- `docs/eskf_on_gal3.md` 和 `docs/occupancy_grid.md` 不存在。本类不依赖 Gal(3) 方程或占据栅格契约。`[pgo.occupancy]` 由 `isRetiredOccupancy` 忽略且不写入 `Config`，没有对应的结构体字段，不记死字段。
- 测试只读源码，未执行。
- `cfg/` 下 profile 没有逐行读。字段是否进入运行时，以 `src/common/config.cpp` 的字段表、`isLegacyIgnored` 和算法读取点为准。
- 没有通读 `external/`、`website/`、`.site-dist/`、`benchmarks/`、`docs/designs/`、`docs/robust-frontend/`、`docs/benchmarks/`、`scripts/`、`skill/`、`.github/`、`licenses/`、`tools/`、`README.zh.md`。符号检索扫到 `docs/designs/` 和 `docs/robust-frontend/` 里的遗留键讨论文字，以及 `docs/designs/collapse-suffix2.md` 对 `STATE_DOF` 注释的讨论；这些不是调用点。本复核没有逐行重读 `cloud_ingest`、`tum`、`utils`、`ring_buffer`、`imu_init`、`archive`、`pipeline`，没有从这些文件新收条目。
- `voxelmap.cpp` 匿名命名空间（253–1114 行）里的符号没有外部链接，只在本翻译单元检索。安装头符号在两个包装仓库的全树里没有按名出现。没有查工作区以外的安装前缀、构建树或其他下游，所以安装头符号保持待核实。
- 与 01 交叉的符号已在当前代码重核。`GetNavState`、`GetSysState`、`GetDynamicState`、`GetKFState`、`Vec_6`、`Mat_61` 有库内调用，不收录。`give_evaluate` 仍被调用。不重复 03 的 `only_residual`、`KNNHeap`，也不重复 04 的 `max_frames + 1`、量程双写、协方差双写。
结果计数：确定缺陷 0，维护风险 5，待核实 3

## 2. 维护风险

### B-RISK-001 · 被忽略的 Pgo 字段仍留在结构体

- ID: B-RISK-001
- Severity: Medium
- Category: dead code
- File/Line: src/sapphire/include/sapphire/common/types.hpp:168-212
- Origin: not applicable
- Evidence: `Config::Pgo` 仍承载全局地图叶子。`kNumbers` 在 `src/common/config.cpp:363` 写入 `pgo.map_voxel_size`，`loadSchema` 在 421–427 行按该表赋值，`validateSchema` 在 450–452 行按该表检查正数。`PoseGraphBackend::Impl::processRequests` 在 `src/backend/pose_graph.cpp:192` 把它传给 `globalMap`。168–212 行这 23 个成员的 TOML 键在 `kPgoLegacy` 的 184–206 行：`keyframe_distance`、`keyframe_rotation`、`loop_min_time_separation`、`loop_min_travel_distance`、`loop_max_rotation`、`loop_search_radius`、`loop_search_stride`、`target_frame_count`、`source_voxel_size`、`target_voxel_size`、`source_travel_radius_m`、`source_max_range_m`、`source_max_frames`、`lidar_min_inliers`、`lidar_max_iterations`、`lidar_max_correspondence_m`、`lidar_min_overlap`、`lidar_max_fitness_m2`、`lidar_translation_sigma_m`、`lidar_rotation_sigma_rad`、`max_constraint_error_sigma`、`update_period_sec`、`map_frame_stride`。同一数组的 183 行还有 `pgo.enabled`。`isLegacyIgnored` 让 `rejectUnknownKeys` 跳过这些键，字段表不写它们。在 `src/sapphire` 的 `*.hpp`、`*.cpp` 里，这 23 个标识符出现在结构体定义和字段注释、`kPgoLegacy` 字符串，以及 `types.hpp:126` 对 `lidar_min_inliers` 的注释。`tests/config_test.cpp:358` 的夹具还有字符串 `keyframe_distance = 1.5`。没有 `config.pgo.<这 23 个成员>` 的读取。`expectMethodBRuntime`（54–58 行）在 57 行断言 `pgo.enabled` 仍为 false，不断言 `keyframe_distance`。`Config config;` 使用结构体默认值，加载器不覆盖这 23 个成员，因此夹具里的 1.5 留在文件里，成员保持 `types.hpp:168` 的 0.5。`pgo.enabled` 被测试读取，用来锁定「不是开关」；本条不包含它，也不包含 `map_voxel_size`。当前行为符合 DESIGN：遗留原前端键被忽略，全局地图只用 `pgo.map_voxel_size`。
- Trigger: 下一次在库内读取上述任一成员，同时该键仍留在 `isLegacyIgnored`。
- Impact: 读到的是 `types.hpp` 里的默认值。profile 里的同名键不会进入结构体。`testLegacyFrontendKeysStayIgnored` 仍可通过，因为它不检查这些成员。结构体注释把它们写成回环和关键帧参数，和加载器的忽略列表放在一起，下一次改配置时会改到默认值，运行路径仍不读这些字段。
- Recommendation: 保持 `Config::Pgo` 和 `map_voxel_size` 的加载与读取。算法继续不读这 23 个成员。要让某个键重新生效，需要同时从 `isLegacyIgnored` 移除并让加载器写入。这些成员在已安装的 `types.hpp` 里，删除会改变 `Config` 的布局；本条不把删除当作已经安全的做法。
- Confidence: High

### B-RISK-002 · 未调用的重力惯性残差

- ID: B-RISK-002
- Severity: Low
- Category: dead code
- File/Line: src/sapphire/src/backend/voxelmap.cpp:589-658
- Origin: not applicable
- Evidence: `give_evaluate_g` 是匿名命名空间（253–1114 行）里 `BundlePreintegration` 的成员。`src/sapphire` 的 `*.{hpp,cpp,h,cc,cxx,cmake,txt,in}` 只有 589 行这一处定义；两个包装仓库的全树没有这个名字。匿名命名空间使本翻译单元以外不能链接。`CMakeLists.txt:69` 把 `src/backend/voxelmap.cpp` 编进静态库 `sapphire`，没有单独目标。正在执行的是同签名的 `give_evaluate`（524–587 行）：`divide_thread` 在 903 行以 `jac_enable == true` 调用，`only_residual` 在 945 行以 `false` 调用。两处都把 `jtj` 分配为 `2 * kInertialDimension`（897–898 行、928–929 行），即 30。`adjustInertial` 在 1155 行把 `pre.information` 设为 `pre.cov.inverse()`，`give_evaluate` 在 552 行使用这份 `information`，雅可比是两个 15 维状态（578–582 行）。`give_evaluate_g` 在 619 行对 `cov` 再求逆，645–651 行多写 3 列重力雅可比，648 行的宽度是 `2 * kInertialDimension + 3`。`add_imu` 写 `cov` 发生在 `integrate`（1055 行），早于 1155 行求逆；此后活路径不再写 `cov`。
- Trigger: 下一次把 903 行或 945 行的调用从 `give_evaluate` 换成 `give_evaluate_g`，或只改 `give_evaluate_g` 的残差、信息矩阵或雅可比。
- Impact: 当前 `adjustInertial` 的惯性残差只经过 `give_evaluate`，`give_evaluate_g` 不参与结果。把 903 行换过去之后，`jtj` 变成 33 列，904 行仍按 30×30 累加。只改 `give_evaluate_g` 时，运行中的残差保持 `give_evaluate` 的公式，未执行的那份继续和它对着放。
- Recommendation: 删除 `give_evaluate_g`。`divide_thread` 和 `only_residual` 继续调用 `give_evaluate`。该成员不在安装头里，`adjustInertial` 的公开签名和当前 BA 行为保持不变。
- Confidence: High

### B-RISK-003 · 未调用的预积分拼接

- ID: B-RISK-003
- Severity: Low
- Category: dead code
- File/Line: src/sapphire/src/backend/voxelmap.cpp:668-692
- Origin: not applicable
- Evidence: `BundlePreintegration::merge` 与 `give_evaluate_g` 在同一个匿名命名空间里。`src/sapphire` 的 `*.hpp`、`*.cpp` 里，`.merge(` 和 `void merge(` 只有 668 行这一处定义。两个包装仓库的全树没有对应调用。匿名命名空间排除本翻译单元以外的链接，`CMakeLists.txt` 也没有单独目标。活路径是 `integrate`（1039–1057 行）：它按 IMU 采样调用 `add_imu`（485–522 行，调用点 1055 行），用单步 `dt` 更新 `R_delta`、`p_delta`、`v_delta`、`cov` 和偏置雅可比。`adjustInertial` 在 1153 行对每个相邻帧调用 `integrate`。`merge` 用另一段 `BundlePreintegration` 的 `dtime`、`R_delta`、`p_delta`、`v_delta` 和 `cov` 做整段拼接，并改写 `R_bg`、`p_bg`、`p_ba`、`v_bg`、`v_ba`。本翻译单元没有调用它的语句。
- Trigger: 下一次修改预积分的状态转移或协方差时改 `merge`，或开始调用 `merge`。
- Impact: 当前子图预积分只走 `add_imu`。`merge` 不执行。之后若只维护 `merge`，拼接公式和实际单步积分各自保留一份。若相邻帧改走 `merge`，进入 BA 的 `R_delta`、`p_delta`、`v_delta`、`cov` 和偏置雅可比会换成这一套整段转移。
- Recommendation: 删除 `merge`。预积分继续只走 `integrate` 里的 `add_imu`。函数在匿名命名空间，已安装头和 `adjustInertial` 的公开行为保持不变。
- Confidence: High

### B-RISK-004 · 未调用的状态运算符

- ID: B-RISK-004
- Severity: Low
- Category: dead code
- File/Line: src/sapphire/src/backend/voxelmap.cpp:346-363, src/sapphire/src/backend/voxelmap.cpp:428-434
- Origin: not applicable
- Evidence: 三个运算符都在上述匿名命名空间内，只有 `voxelmap.cpp` 这个翻译单元能调用它们。全文件的 `+=`、`-=` 检索里，`BundleState::operator+=`（346–353 行）和 `PointCluster::operator-=`（428–434 行）只有定义。`BundleState::operator-`（355–363 行）的定义行不含 `-=`，同样只有这一处定义。`operator+=` 用右乘 `bundleRotationExp` 更新 `R`，并累加 `p`、`v`、`bg`、`ba`，作用对象是 `*this` 的当前值。`damping_iter` 在 990–995 行每次都从已接受的 `x_stats[j]` 把同一组增量写进 `x_stats_temp[j]`，没有 `x_stats_temp[j] +=`。1221–1225 行写的是 `corrected` 的旋转、平移，以及 `states[frame]` 的 `v`、`bg`、`ba` 字段，也不是 `BundleState::operator+=`。`operator-` 用 `bundleRotationLog` 和位置、速度、偏置差组成 15 维向量；`give_evaluate` 在 546–550 行直接写残差，文件里没有两个 `BundleState` 相减。`PointCluster::operator+=` 在 832 行（`sig += pcr`）和 1103 行（`total += transformed`）执行。`operator-=` 没有调用。`BundleState::operator=` 在 1009 行的向量赋值中使用，不在本条。
- Trigger: 下一次用 `operator+=` 替换 990–995 行，用 `operator-` 写状态差，或用 `operator-=` 改点簇矩。
- Impact: 这三个运算符当前都不执行。子图 BA 的回缩是 990–995 行，点簇累加是 `operator+=`。把 990–995 行换成对临时状态做 `+=` 时，增量会叠在临时状态的当前值上，现有代码则每次从 `x_stats[j]` 重算。只改这三个运算符时，正在运行的 BA 保持原写法。
- Recommendation: 删除这三个未调用运算符。保留 990–995 行的回缩，以及 `PointCluster::operator+=` 的两处调用。运算符不在安装头里，公开行为保持不变。
- Confidence: High

### B-RISK-005 · LocalMap 的 Scalar 参数没有被方法使用

- ID: B-RISK-005
- Severity: Low
- Category: dead code
- File/Line: src/sapphire/include/sapphire/frontend/localmap.hpp:133
- Origin: not applicable
- Evidence: `LocalMap<Point, Scalar>` 的类体和 `insert`、`getTopK`、`getTopK_VN`、`getMap`、`resetMap`、`clear`、`printInfo` 只在模板头上写出 `Scalar`。`localmap.hpp` 里 `Scalar` 这个记号没有出现在方法体中。方法体使用 `Point`、`float` 距离和 `KNNHeap<5, Point>`；距离成员 `resolution_` 等也是 `float`。库内唯一实例化是 `Registration` 的成员 `LocalMap<V3, scalar>`（`include/sapphire/frontend/registration.hpp:89`）。`scalar` 在 `ieskf.hpp:12` 定义为 `float`。该实例有调用：`registration.cpp:192` 和 `:419` 调用 `insert`，`:299` 调用 `reset_max_group`，`:340` 调用 `getTopK`。当前这一实例的搜索和插入按 `Point` 与 `float` 运行，和第二个实参同为 `float` 一致。
- Trigger: 下一次把第二个模板实参换成别的类型，或在某个方法体里把 `Scalar` 当作距离或坐标的数值类型。
- Impact: 现有 `getTopK` 和 `insert` 不随第二个实参改变。签名仍要求调用方写出这个参数。下一次修改若以为换了地图精度，搜索距离和坐标仍走 `Point` 和 `float`。
- Recommendation: 保持现有 `LocalMap<V3, scalar>` 实例和已安装的两参数签名。方法体继续使用现在的 `Point` 和 `float` 距离。删掉该参数会改变已安装头，本条不把删除当成内部清理。
- Confidence: High

## 3. 待核实

### B-VERIFY-001 · getTopK_VN 在库内和包装仓库没有调用

- ID: B-VERIFY-001
- Severity: Low
- Category: dead code
- File/Line: src/sapphire/include/sapphire/frontend/localmap.hpp:197, src/sapphire/include/sapphire/frontend/localmap.hpp:384-404
- Origin: not applicable
- Evidence: 声明在 197 行，定义在 384–404 行。它在 390 行读 `nearby_grids_`（230–239 行）；该数组只在这里被读。库内搜索调用的是 `getTopK`（`src/frontend/registration.cpp:340`）。检索范围：`src/sapphire` 排除 `external/` 后的全树，以及 `src/sapphire_ros1`、`src/sapphire_ros2` 的全部文件。这些范围内 `getTopK_VN` 没有调用点。`CMakeLists.txt:199-200` 用 `install(DIRECTORY include/)` 安装这个头。没有查工作区以外的安装前缀或其他下游。
- Trigger: 库外代码包含已安装的 `localmap.hpp` 并调用 `getTopK_VN`。这一环没有在包装仓库以外核实。
- Impact: 库内最近邻走 `getTopK`。在库外调用被排除之前，不能把 `getTopK_VN` 写成已经证实的死代码。`nearby_grids_` 是否只为这条库内未使用的路径服务，同样还不能定。
- Recommendation: 库内搜索继续走 `getTopK`。在确认已安装头没有库外调用者之前，保留 `getTopK_VN` 的公开声明。
- Confidence: Medium

### B-VERIFY-002 · LocalMap 若干公开方法在库内没有调用

- ID: B-VERIFY-002
- Severity: Low
- Category: dead code
- File/Line: src/sapphire/include/sapphire/frontend/localmap.hpp:190-205
- Origin: not applicable
- Evidence: `printInfo`（声明 190，定义 464–467）、`getMap`（191，408–428）、`resetMap`（192，432–450）、`decrease_max_group`（203–205）在检索范围内没有调用点。检索范围与 B-VERIFY-001 相同：`src/sapphire` 排除 `external/` 后的全树，以及两个包装仓库的全部文件。`clear`（457–460）只被 `resetMap` 在 435 行调用。`resetMap` 在 448–449 行把 `reset_map_` 设为 true、`reset_map_count_` 设为 10；`insert` 在 265–271 行在该标志为真时提前返回。库内唯一的 `LocalMap` 是 `Registration::map_`。它在 `registration.cpp:192` 和 `:419` 调用 `insert`，在 `:340` 调用 `getTopK`，在 `:299` 调用 `reset_max_group`，不调用 `resetMap`。这些方法都在被 `install(DIRECTORY include/)` 安装的头里。没有查工作区以外的安装前缀或其他下游。
- Trigger: 库外代码对自建的 `LocalMap` 调用 `resetMap`、`getMap`、`printInfo` 或 `decrease_max_group`。库内的 `Registration::map_` 没有这条调用。
- Impact: 就 `Registration` 这条调用链而言，`insert` 的 `reset_map_` 分支没有被置位。因为方法在安装头里，不能把这条分支或这些方法写成已经证实不可达。
- Recommendation: 保持这些公开方法的签名。库内滚动地图继续使用 `insert`、`getTopK` 和 `reset_max_group`。确认没有库外调用者之前，不删除它们。
- Confidence: Medium

### B-VERIFY-003 · 三个公开类型或别名只有定义

- ID: B-VERIFY-003
- Severity: Low
- Category: dead code
- File/Line: src/sapphire/include/sapphire/common/types.hpp:58-63, src/sapphire/include/sapphire/common/types.hpp:115-132, src/sapphire/include/sapphire/frontend/ieskf.hpp:103
- Origin: not applicable
- Evidence: `NavigationState`（`types.hpp:58-63`）、`RegistrationConfig`（`types.hpp:115-132`）、`iEskf::STATE_DOF`（`ieskf.hpp:103`）在 `src/sapphire` 的 `*.hpp`、`*.cpp` 里只有定义。`docs/designs/collapse-suffix2.md` 讨论过 `STATE_DOF` 注释里的 `g_2`，该处不是调用。测试没有引用这三个名字。检索范围：`src/sapphire` 排除 `external/` 后的全树，以及 `src/sapphire_ros1`、`src/sapphire_ros2` 的全部文件；包装仓库没有这三个名字。三个符号都在 `install(DIRECTORY include/)` 安装的头里。`GetNavState`、`GetSysState`、`GetDynamicState`、`GetKFState` 有库内调用，不在本条。`Vec_6` 和 `Mat_61` 在滤波器、配准、子图和测试里被使用，不在本条。没有查工作区以外的安装前缀或其他下游。
- Trigger: 库外代码包含已安装头并使用 `NavigationState`、`RegistrationConfig` 或 `iEskf::STATE_DOF`。
- Impact: 库内流水线不依赖这三个名字。在库外引用被排除之前，不能把它们写成已经证实的死代码，也不能据此删除已安装类型。
- Recommendation: 保持这三个已安装声明。库内新增对它们的读取时，需要同时有调用方。确认没有库外按名引用之前，不删除。
- Confidence: Medium
