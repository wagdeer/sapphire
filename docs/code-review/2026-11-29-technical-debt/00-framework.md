# Sapphire 核心库技术债审计框架

本文件是本次审计的操作合约。后续分类审查和复核都按这里执行。它不是对外说明。

模式：Mode B 技术债审计。审当前代码库状态，不审某次 diff。

项目阶段：优化阶段。审查标准对齐成熟开源库：模块边界清楚；抽象有真实的第二使用者，或守住明确不变量；名字和类型对得上职责；后续修改不会被隐藏耦合带偏。

本次只写审计文档。本目录允许的文件只有本框架和下面九份分类文档。

## 1. 目的与非目标

目标：找出当前树上可以复查的缺陷，以及具体的维护风险。每条都要能回到代码、调用点和已写明的契约。

非目标：

- 不改源代码、测试、CMake、配置、设计文档。
- 不提供补丁，不在文档里写可以粘贴的修改。
- 不推荐大重写，不把「换一种架构也能工作」写成问题。
- 不用发现数量衡量完成度。某一类没有条目，是允许的结果。
- 不把个人风格偏好、读起来别扭、或「像 AI 写的」当成发现。

用户已观察到的坏味道，只作为优先看的证据方向：函数名和逻辑过重；为完成某个功能临时加的结构体或类。方向本身不自动成立。追踪后行为正确、边界真实的，丢弃。

## 2. 范围、基线、禁止扩大的目录

范围只包括 `/home/bindeer/git/sapphire_ws/src/sapphire` 的当前工作树。

基线：当前工作树，不是某个 commit range，也不是未提交 diff。分类摘要里的 Baseline 写「当前工作树」，并附上审查开始时只读命令 `git rev-parse HEAD` 的结果，以及 `git status --short` 是否干净。工作树有无关改动时，仍然审当前状态，不要改成 Mode A。本框架撰写时没有记录 HEAD。

优先阅读和追查的库代码：

- `src/sapphire/include/sapphire/`
- `src/sapphire/src/`
- `src/sapphire/tests/`
- `src/sapphire/cfg/`
- `src/sapphire/cmake/` 和 `src/sapphire/CMakeLists.txt`，只用来核对目标、导出和依赖，不改

`docs/DESIGN.md` 的 Layout 写的是 `include/sapphire/{odometry,backend,mapping}` 和 `config.hpp`。本次列目录时，头文件和实现下直接看到的子目录是 `frontend`、`common`、`backend`、`system`。审查按磁盘上的文件走。目录名和 DESIGN.md 不一致，本身不是缺陷。`config.hpp` 有没有，打开公开头文件后再说，不要凭本框架判断它缺失。

以下路径在 `src/sapphire` 里面，但不要当作库实现去审，也不要凭它们的文风或生成物记缺陷：

- `external/`：第三方代码。只在库的调用方式违反契约时，写库这边的调用点。
- `website/`、`.site-dist/`：站点与生成物。
- `benchmarks/runs/`：跑分产物。
- `docs/benchmarks/`、`benchmarks/method_b.md`、`benchmarks/method_b.csv`：README 写明那是旧的 A/B 记录，不是当前基准。
- `docs/code-review/` 里本目录以外的既有报告：只可当线索，不是证据。
- `docs/designs/`、`docs/robust-frontend/`：文件存在。本框架没有读它们，没有把它们核定为现行约束。
- `tools/`、`scripts/`、`skill/`、`.github/`：不单独做风格审查。只有调用链从库进入，或它就是库的公开入口时才追。

禁止扩大到这些目录：

- `/home/bindeer/git/sapphire_ws/src/sapphire_ros1`
- `/home/bindeer/git/sapphire_ws/src/sapphire_ros2`
- 数据集、工作区里的构建树和安装前缀、`src/sapphire` 以外的任何目录

诊断命令如果会生成文件，输出写到 `/tmp`。不要在源码树里新建 build、日志或测试输出。

## 3. 审前必读清单

开始判断前先读本框架，再读下面已经核对过的源文档。本框架是摘录。摘录和源文档冲突时，架构事实以源文档为准，范围、产物和证据门槛以本框架为准，并在该分类的覆盖限制里写明冲突。

已核对，必须当作约束来源：

| 路径 | 本次用途 |
|---|---|
| `/home/bindeer/git/sapphire_ws/.agents/skills/sapphire-code-review/SKILL.md` | 只读审计、证据链、严重程度、置信度 |
| `/home/bindeer/git/sapphire_ws/.agents/skills/sapphire-code-review/references/review-modes.md` | Mode B 的边界和禁止事项 |
| `/home/bindeer/git/sapphire_ws/.agents/skills/sapphire-code-review/references/report-format.md` | 条目字段和空结果写法 |
| `/home/bindeer/git/sapphire_ws/.agents/skills/sapphire-code-review/references/checks.md` | 调查提示。类别名本身不是证据 |
| `/home/bindeer/git/sapphire_ws/src/sapphire/README.md` | 公开入口、配置、依赖、历史对比的地位 |
| `/home/bindeer/git/sapphire_ws/src/sapphire/docs/DESIGN.md` | 流水线、配置加载、依赖为什么留下 |
| `/home/bindeer/git/sapphire_ws/src/sapphire/docs/DATASET_REPLAY.md` | 回放时核心可见的目录、结束和轨迹约定 |

工作区内没有 `AGENTS.md`。已搜索 `/home/bindeer/git/sapphire_ws` 下的 `AGENTS.md`，结果为空。不要假设仓库外的 AGENTS 文件约束这次审计。

缺失，不要假设其中的约束：

- `src/sapphire/docs/eskf_on_gal3.md` 不存在。不要发明 Gal(3) 公式、状态布局或残差方向。README 和 DESIGN 只写到 `iEskf`，没有给出方程。
- `src/sapphire/docs/occupancy_grid.md` 不存在。DESIGN 写明加载器忽略 `[pgo.occupancy]`。不要假设还有一份生效的占据栅格契约。
- `src/sapphire/README.zh.md` 存在链接，本框架没有读。不要把它当成额外约束。

既有审查只可当线索，引用前必须在当前代码里重新取证。本框架不采纳其中任何结论：

- `src/sapphire/docs/code-review/REVIEW_2026-07-22_deep_v2.md`
- `src/sapphire/docs/code-review/REVIEW_2026-07-23_occupancy_grid_deep_v2.md`
- `src/sapphire/docs/code-review/REVIEW_2026-07-24_comprehensive.md`
- `src/sapphire/docs/code-review/REVIEW_2026-07-24_docker_fresh.md`
- `src/sapphire/docs/code-review/REVIEW_2026-07-25_deep_audit.md`
- `src/sapphire/docs/code-review/REVIEW_2026-07-25_lie_unification.md`
- `src/sapphire/docs/code-review/LOW_RISK_OPT_2026-07-25.md`
- `src/sapphire/docs/code-review/PERF_REVIEW_2026-07-25.md`
- `src/sapphire/docs/code-review/HOTSPOT_DEEP_ANALYSIS.md`
- `src/sapphire/docs/code-review/PROFILE_REPORT_2026-07-22_baseline.md`
- `src/sapphire/docs/code-review/REVIEW_2026-11-04_architecture_responsibilities.md`

### 已经写明、不算缺陷的设计选择

下面这些是文档里的架构、数值、兼容或回放约定。代码按此实现时，不要记缺陷。

- 核心是 C++17，无 ROS 依赖。ROS 消息、发布、参数、launch、QoS 属于包装层。包装层不在本次范围。
- 公开入口是 `OdometryPipeline`。它自己跑前端：滚动体素地图上的 point-to-plane 配准、`iEskf`、异步子图 bundle adjustment。
- 名字保持 `Registration`、`LocalMap`、`Archive`、`iEskf`。`Submap` 拥有自己的 `gtsam::ISAM2`。
- 配置名保持 `[methodB]` 和 `Config::MethodB`。`methodB.enabled` 不是开关。`pgo.enabled` 也不是开关。
- `methodB.map_directory` 不从 TOML 读。调用方在 `loadConfig` 之后、构造之前设置。空路径拒绝。已存在且非空的目录拒绝。每次运行使用一个尚不存在的目录。
- 构造前需要一段静止 IMU。Method B 用 `imu.gravity` 和加速度均值估计加速度计尺度。不读 `[imu.init]`，不读 `sensor.imu.accel_unit`。
- 扫描用滤波器运动状态去畸变。点时间分类失败则丢掉该扫描。
- `odometry.voxel_size` 是去畸变扫描的采样叶子。滚动地图用自己的体素大小。这是两个数。
- `methodB.max_range_m` 是可选的前端截断，0 表示关闭。`methodB.map_range_m` 是封存子图的范围。二者不同。
- 全局地图导出用 `pgo.map_voxel_size`。
- 传感器输入停止后，先 `finishMapping()`，再读最终轨迹或地图。该调用请求最终快照和全局地图，排空已排队帧，封存打开的子图，然后返回。
- `cfg/` 里一份 profile 对应一套设备。加载器忽略遗留的原前端键，包括 ESKF、registration 和 `[pgo.occupancy]`。其他未知键拒绝。
- GTSAM 留下，是因为每个子图拥有 ISAM2。small_gicp 留下，是因为子图 KdTree 和体素滤波排序用它。
- 依赖版本按 README：CMake 3.16+，C++17，Eigen 3.4，PCL 1.12+，GTSAM 4.3，small_gicp 1.0.1，toml++ 3.4。toml++ 缺失时由 CMake 下载。
- 回放约定里和核心有关的部分：`trajectory_output` 在节点正常退出且 `finishMapping()` 返回后写出 TUM；`kill -9` 和停容器不写；`trajectory_output` 替换 profile 里的 `output.trajectory_dir`。录制回放使用 `use_sim_time` 与 bag 的 `--clock`。时间偏移和 launch 话题属于包装层，不要到包装仓库里审。
- README 里的 NCLT / S3E 对比表是旧记录。不要用那张表要求当前代码保持那些数字，也不要因为它过时就记一条缺陷。
- 代码库若以显式状态或启动失败作为错误策略，不要因为没有使用异常而记缺陷。
- 文档里已经写明的鲁棒性取舍，不要用「更精确的公式」替换，除非证据表明这个取舍本身不成立。

`checks.md` 里的性能、传感器有效性、数值退化和恢复流程没有单独的分类文件。能归入某一类根因时，写入那一类。归不进去就丢弃，不要新开第 10 个文件。单纯「可以更快」丢弃。热路径上已经证明的代价，只有在根因属于下面某一类时才写。

## 4. 九个分类

每个分类子代理只写对应的那一个文件，路径都在本目录下。一次不要写两个。

跨类问题时，放进更贴近根因的那一类。摘要里用一句话注明交叉，例如「与 06 交叉，根因在本类，06 不重复收录」。不要写成两条。

### 01-unnecessary-abstraction.md

不必要的类型和抽象。

查什么：为完成功能临时加的 `struct` / `class`；只包一层的 wrapper；没有第二个真实使用者的框架。先读公开头文件，再用搜索列出全部调用点、测试引用和导出。然后证明它没有独立不变量，也没有所有权、校验、生命周期或稳定公开边界。

证据不足：调用点或测试没搜全；不能排除它被外部代码当作边界；说不清它守住的不变量。放「待核实」，写明没搜完的符号。

必须丢弃：只有一个调用点，但边界真实；名字像临时的，追踪后行为正确；「可以写成自由函数」；读起来像 AI 生成。一个调用点本身不够。

### 02-responsibility-and-boundaries.md

职责纠缠和模块边界。

查什么：一个类型同时做算法、I/O、配置和生命周期，而且这种组合不是文档规定的入口职责；依赖方向违反已写明的规则。核心反向依赖 ROS 类型、发布或参数，属于这一类。

`OdometryPipeline` 按 DESIGN 串起配准、`iEskf` 和异步子图，这是公开入口，不是纠缠。

证据不足：说不清被违反的是哪一条已写明规则，或只看到职责多，没看到后续修改会改错哪一层。

必须丢弃：换一种分层也能工作；想把文档规定的流水线阶段拆开。

### 03-naming-and-control-flow.md

过重的命名与控制流。

查什么：函数名或控制流藏住了契约；调用方因此走错语义；一个函数捆住多阶段副作用，并且能指出下一次修改会错在哪一步。

证据不足：只能说明难读，指不出错误的修改点或错误语义。

必须丢弃：长名字、缺注释、格式、换行、个人觉得绕。这些单独出现时不收录。这一类允许整份是 No Findings。

### 04-duplication.md

重复实现和分叉的不变量。

查什么：按行为判断，不按表面相似。两处必须已经在不变量上分叉，或后续只改一处会造成具体错误。写清两边的输入、单位、失败行为和更新顺序。

证据不足：看起来像，但没有对上两边的输入输出契约，也不能指出只改一处时的具体错误。

必须丢弃：表面相似；文档规定必须不同的量，包括 `odometry.voxel_size`、滚动地图自己的体素、`methodB.max_range_m`、`methodB.map_range_m`、`pgo.map_voxel_size`。

### 05-dead-code.md

死代码和不可达路径。

查什么：定义、声明、公开头文件导出、显式实例化、测试、注册表、CMake 目标。把实际搜过的符号写进摘要。

证据不足：库内找不到使用者，但不能排除外部链接或注册。放「待核实」，不要写成已经证实的死代码。

必须丢弃：没搜全就宣布不可达；测试或公开头文件仍引用的代码。

### 06-ownership-concurrency.md

所有权、生命周期、并发和关闭。

查什么：构造、交付、回调捕获、队列、共享可变状态、锁或 happens-before、关闭通知、join、析构。把这条链写进 Evidence。回调捕获 `this`、引用、迭代器或 `shared_ptr` 别名时，追到所有者寿命结束之后还有没有使用。

证据不足：没走完关闭或 join；看不到同步关系；只看到裸指针或智能指针，没追寿命。

必须丢弃：智能指针本身；追踪后非拥有且调用约定保住寿命的观察指针。理论竞态而没有共享状态和交错，不收录。

### 07-hidden-dependencies.md

隐式依赖。

查什么：全局、单例、函数内部的文件或时钟或环境变量、线程局部状态、没有出现在公开参数里的配置。后果要落到可重复性、测试隔离，或调用方不知道的输入。

证据不足：不能确定该状态是不是故意的进程级契约，而且文档没写。放「待核实」。

必须丢弃：README 和 DESIGN 已经写明的 `map_directory`、TOML 加载和 `finishMapping`；日志库存在本身。

### 08-errors-and-contracts.md

错误处理与对外契约。

查什么：失败对调用方是否可观察；公开 API 的前提和 `cfg/` 加载是否一致；错误是否留下仍被当作成功使用的半初始化对象。畸形输入、缺键、非法帧是否按已写明规则拒绝。

证据不足：没把调用点读完，不知道失败能不能被看见；半初始化只是推测。

必须丢弃：因为没用异常；文档已经写明的拒绝和忽略，包括空 `map_directory`、已存在且非空的目录、遗留前端键忽略、其他未知键拒绝。

### 09-slam-invariants.md

坐标系、时间、外参、数值约定。

查什么：从生产者追到消费者。确认实际的父帧/子帧方向、乘法顺序、逆、单位、时间基准、外参施加次数。去畸变和 IMU 传播是否消费同一个运动模型。初始化对重力、偏置、尺度、四元数的守卫是否和 DESIGN 一致。

不得只凭变量名判断矩阵方向。

证据不足：只看到名字或一段乘法，没有接到生产者或消费者；因为缺少 `eskf_on_gal3.md` 而无法核对方程。缺方程时不要把猜想写成缺陷。

必须丢弃：只凭变量名下结论；用另一套架构或更精确公式替换已写明的取舍；把包装层的 launch 时间偏移写成核心缺陷。

传感器无效数据若根因是「失败不可观察」或「半初始化」，放 08。根因是帧、时间、外参或数值约定时，放 09。

## 5. 证据标准

每条「确定缺陷」和「维护风险」必须同时有这五环：

1. 受影响代码和执行上下文。写出谁调用、在流水线哪一步、状态已经是什么。
2. 被违反的不变量、API 契约或架构规则。规则必须来自代码里的契约，或本框架第 3 节列出的已写明约束。
3. 用支持的输入或现实运行状态能到达的触发条件。
4. 可观察后果。缺陷写错误结果或资源失败。维护风险写后续哪一次具体修改会改错，以及错在什么行为上。
5. 已有保护、测试或调用约定为什么没有挡住它。写明看过的测试或守卫。

五环缺任何一环，就放「待核实」，并写明缺的是哪一环。「待核实」里禁止写成已经证实。禁止用「已确认」「会导致」「存在缺陷」描述还没闭合的链。

「确定缺陷」里禁止使用：可能、大概、或许、也许、应该会、might、may、probably、could。这些词出现，就说明它还不该放在这一节。

维护风险必须说明当前证据下行为是对的，以及未来哪类修改会失败。不能只说代码不优雅。

禁止勉强发现：

- 不要为了让某一类不空，收录边界情况、一次性脚手架，或「读起来像 AI 写的」。
- 读起来别扭，但追踪后行为正确、边界真实，就丢弃。
- 禁止用编译器警告、TODO、命名、格式单独当缺陷。它们只有在藏住契约，并且其余四环也成立时，才能作为证据的一部分。
- 禁止推荐「先这样绕过再验证」。
- Recommendation 只写最小方向：保持公开行为，保持已验证的帧、时间、外参和估计器语义。不写补丁。不写未经调用链证明的重构草图。不写大重写。
- 意图或不变量无法确立时，标成不确定，放「待核实」或直接丢弃。不要写成事实。
- 个人风格偏好不是发现。
- 置信度描述证据把握，不描述严重程度。不要因为别的代码库里这种写法常见错，就把置信度写高。

Mode B 的 Origin 固定写 `not applicable`。不要写 introduced by this diff，也不要写 pre-existing。

## 6. 严重程度与置信度

严重程度：

- Critical：立即数据损坏、内存不安全、确定性崩溃、安全相关失败，或必然的灾难性回归。
- High：现实输入下很可能错误的轨迹或状态、竞态或死锁、严重资源失败，或重大契约违反。
- Medium：影响有界的缺陷或维护风险，可信的边界条件，或热路径上有意义的代价。
- Low：有限的维护代价，没有已证明的行为危害。

置信度：

- High：五环都在当前代码、调用点和测试或守卫上核对过。
- Medium：主要链路核对过，仍有一个不影响归类的细节没闭合。这种情况下，不能放「确定缺陷」。
- Low：只够怀疑。只能放「待核实」，或者丢弃。

维护风险的严重程度按未来修改的代价和失败范围定，不按当前是否已经算错定。当前已经算错的，放「确定缺陷」。

## 7. 每份分类文档的必须结构

用简体中文。按这个顺序写。

摘要用这些字段：

```text
Mode: Technical Debt Audit
Scope: src/sapphire 下本类实际追查的路径
Baseline: 当前工作树，附 HEAD 和 git status --short 的只读结果
本类查过的文件：
查过的测试/调用点：
覆盖限制：
结果计数：确定缺陷 n，维护风险 n，待核实 n
```

然后只保留有条目的节，顺序固定：

1. 确定缺陷
2. 维护风险
3. 待核实

某一节没有条目，就不要写那一节。三节都没有，就写 No Findings，并列出查过的文件、调用点、测试和残留限制。不要为了避免空白去制造低价值条目。

每条用这个字段顺序：

```text
### B-DEF-001 · 短标题

- ID: B-DEF-001
- Severity: Critical | High | Medium | Low
- Category: 见下表
- File/Line: src/sapphire/...:行号或起止行
- Origin: not applicable
- Evidence:
- Trigger:
- Impact:
- Recommendation:
- Confidence: High | Medium | Low
```

ID 前缀：

- 确定缺陷：`B-DEF-001` 起，本文件内递增。
- 维护风险：`B-RISK-001` 起，本文件内递增。
- 待核实：`B-VERIFY-001` 起，本文件内递增。

编号各文件各自从 001 开始。跨文件引用时带上文件名。节内先按严重程度，再按影响范围排序。Critical 在前，Low 在后。

Category 只用这些值：

| 文件 | Category |
|---|---|
| 01 | unnecessary abstraction |
| 02 | responsibility |
| 03 | naming and control flow |
| 04 | duplication |
| 05 | dead code |
| 06 | ownership 或 concurrency，取更贴近的一个 |
| 07 | hidden dependency |
| 08 | API boundary |
| 09 | frames、time、numerical stability 之一，取更贴近的一个 |

引用代码只保留证明结论所需的最少行。路径用仓库内相对路径 `src/sapphire/...`。不要贴整函数。

## 8. 子代理工作规则

分类子代理：

- 开始前先读本框架。
- 一次只负责一个分类文件。只新建或覆盖自己的那一份。不改本框架，不改其他分类文档，不改源代码、测试、CMake、配置和设计文档。
- 先读公开头文件，再读实现。用搜索找全部调用点，不要假设眼前这一处是唯一使用者。
- 对并发、生命周期、死代码、多余类型，在摘要里写下实际查过的调用点和测试。
- 发现跨类时，放在更贴近根因的那一类，摘要里交叉引用一句，不复制成两条。
- 写完即停。不实现修复，不跑会在源码树里生成产物的构建。

复核子代理在全部分类文档落地后进行：

- 不采信原文结论。逐条打开被引用的文件和行。
- 结论与代码不符，就改那份分类文档。
- 证据不足，就降级到「待核实」或删除。
- 可以修正行号、严重程度、触发条件和影响。
- 不要为了显得仔细而新增未经完整追踪的条目。
- 原文漏掉了同一类里已经能完整证明的问题，可以补上，但必须用同一套字段，并自己把五环补全。
- 不借机扩大范围，不审包装层、数据集或其他目录。
- 只改被复核的分类文档。不改源代码，不改本框架。

管理者串行派出分类审查。不要并行写同一目录下的多份分类文档。

## 9. 覆盖记录要求

每份分类文档的摘要都要写清：

- 本类打开过的目录和文件。
- 没读的目录。没读就写没读，不要把未读代码说成已审查。
- 缺失的文档。至少说明 `eskf_on_gal3.md` 和 `occupancy_grid.md` 不存在；若本类依赖它们，写明因此不能核对哪条约束。
- 没跑的测试。读了测试源码但没执行，就写「读了源码，未执行」。
- 搜过的符号、调用点和搜不到使用者时还不能排除的外部链接或注册。

覆盖限制写在摘要里。不要在正文用「整个核心已审查」这类句子。
