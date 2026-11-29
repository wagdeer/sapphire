# 用 ankerl::unordered_dense 换掉 Robin Hood

- **状态：** 对照过 [martinus/unordered_dense](https://github.com/martinus/unordered_dense) 的 README、`doc/design.md`、`doc/usage.md`、`doc/upgrading-to-5.md`（main，5.2.0）。代码已经换完，Robin Hood 头文件已删。
- **日期：** 2026-11-29
- **机器：** 这台 WSL，Ubuntu 22.04，g++ 11.4.0，`sapphire` 已是 C++17。
- **结论：** 换 `ankerl::unordered_dense::map`。它是头文件，C++17，两份头文件放进 `external/` 就能编，不用装 Boost。`boost::unordered_flat_map` 在整数键的纯 `find` 上更快，但这台机器的官方源只有 Boost 1.74，那个类型从 1.81 才有。

## 1. 现在用的是什么

过去 `src/sapphire/external/tsl/` 里有两份头文件哈希表，都是 Robin Hood，MIT。这些头文件现在已经删掉：

| 文件 | 来源 | 类型 |
|---|---|---|
| `robin_map.h`、`robin_hash.h`、`robin_growth_policy.h` | tessil/robin-map | `tsl::robin_map` |
| `robin_hood.h` | martinus/robin-hood-hashing 3.11.5（2021，已停更） | `robin_hood::unordered_flat_map` |

`CMakeLists.txt` 把 `external/` 加进公开头文件路径。没有单独的库要链接。`src/sapphire` 自己不包含任何 Boost 头。

三处调用都是体素坐标到数据的索引，值很小，热路径是 `find`，邻域查询里未命中很多：

| 位置 | 表现在的类型 | 键 → 值 | 访问 |
|---|---|---|---|
| `LocalMap::grids_` | `tsl::robin_map` | `Eigen::Vector3i` → `std::list` 迭代器 | 每个查询点对邻域做多次 `find`，容量到 100 万。体素本体在 `data_`。容量满了才按键 `erase` 一次 |
| `GaussianVoxelMap::index_` | `tsl::robin_map` + `std::pmr` 分配器 | `VoxelKey` → `uint32_t` | 插入后按邻域查找。`IndexMemory` 只为把分配字节算进 `residentBytes()`。`erase` 只出现在插入失败的回滚 |
| `VoxelSampler::voxel_map_` | `robin_hood::unordered_flat_map` | 打包的 `size_t` → `size_t` | 每个点一次 `find` / `emplace`，每帧 `clear`，预留 1 万 |

`robin_hood` 不接受自定义分配器，所以后一张表和前两张不是同一份实现。`unordered_dense` 接受 `std::allocator` 和 `std::pmr::polymorphic_allocator`，有 `ankerl::unordered_dense::pmr` 别名，三张表可以收成同一种。

## 2. 这个库实际是什么

`ankerl::unordered_dense::{map,set}` 是 `std::unordered_map` 的近替代，MIT，要求 C++17。当前发布是 5.2.0。5.0 已经把 4.x 的 Robin Hood 索引换成了 group index。作者就是 `robin_hood.h` 的 Martin Ankerl。

数据分成两块：

- 值在一条 `std::vector` 里，迭代器就是 vector 的迭代器，遍历按插入顺序，直到发生 `erase`。
- 索引是一组 16 个槽的块，每块 88 字节：16 个指纹、8 个溢出计数、16 个 `uint32` 下标。查找时一条 SSE2 指令比较 16 个指纹。x86-64 的 SSE2 是基线，不用加 `-march`。

未命中时，指纹对不上就不再去碰值；溢出计数是 0 就可以停，没有墓碑。删除会把 vector 最后一个元素换进空位，所以 `erase` 要第二次查找。值是迭代器或 `uint32_t` 时，这次搬移很便宜，贵的是第二次查找。`LocalMap` 只在容量满了之后每次插入伴随一次 `erase`，不是每个点都删。

和调用方有关的几条：

- `try_emplace`、`insert`、`erase`、`reserve`、`clear` 都在，签名与 4.x 和标准容器相同。`voxelmap` 里 `auto [where, inserted] = index_.try_emplace(...)` 然后 `index_.erase(where)` 对得上。
- `pair` 里的键不是 `const Key`。现有代码用 `iter->first` / `iter->second`，不依赖 `pair<const Key, T>`。
- 插入和删除会使 map 自己的迭代器和引用失效。这三处拿到迭代器后立刻使用，不跨一次插入保存。`LocalMap` 存的是 `std::list` 的迭代器，换值 vector 里最后一个元素不会让 list 迭代器失效。
- 默认负载因子 0.8，`bucket_type::group` 最多约 42 亿个元素，索引大约每槽 5.5 字节。100 万体素用默认桶类型就够。
- 没标成充分混洗的哈希，库会再混一次。`HASH_VEC` 和 `VoxelKeyHash` 不要加 `is_avalanching`。
- `index_bytes()` 加上 `values().capacity() * sizeof(value_type)` 就是这张表向分配器要过的字节。`residentBytes()` 可以继续用现在的 `IndexMemory`，因为索引会 rebind 同一份分配器；也可以改成直接问这两个数，那份计数分配器就可以去掉。

只读的表在反复增删之后，探测会从大约 1.03 个组变成 1.14 个组，然后停住，不会像墓碑那样一直变长。`getTopK` 是纯 `find`，不会触发“写操作时把元素搬回 home group”。真要收回这点，对长寿命的 `grids_` 调一次 `rehash()`。

## 3. 和 Boost 那张表比，差在哪

作者自己的 README（5.2.0，Ryzen 9 7950X，clang 22）写明：把 `iterate` 算进几何平均时这张表领先；只按 `find` 排序，它是十四个里的第七。整数键的 `find` 和 churn，`boost::unordered_flat_map` 的耗时大约是它的 0.73 和 0.59。Boost 胜在键就放在控制字旁边，命中少一次间接加载。

这三处命中之后本来就要再跳一次：`grids_` 跳到 `std::list` 节点，`index_` 跳到 `planes_[i]`，`voxel_map_` 跳到 `points_[i]`。纯 `uint64 → uint64` 微基准里那次间接加载，在这里不是最后一次访存。未命中只比指纹和溢出计数，`coarseLookup` 的 27 次邻域查询里大部分是这条路径。

所以查找上 Boost 仍然更快，差距不是一个数量级。换 `unordered_dense` 换不来轨迹误差上的可见差别。

## 4. 这台机器要不要额外安装

不用。库是头文件。放进仓库只需要两份，并保持同一目录：

- `include/ankerl/unordered_dense.h`
- `include/ankerl/stl.h`

`stl.h` 只有标准库的 include。`huge_page_allocator.h` 和 `mapped_view.h` 是可选项，这三张表用不到。CMake 继续把 `external/` 放进 include 路径即可，没有新的链接库。也可以 `find_package(unordered_dense)`，没有必要为两份头文件做一次安装。

环境核对（2026-11-29）：

| 检查 | 结果 |
|---|---|
| g++ | 11.4.0，`-std=c++17` 可用 |
| `CMAKE_CXX_STANDARD` | 17 |
| `/usr/include/boost`、`libboost-dev`、`libboost_*.so` | 都没有 |
| `apt-cache policy libboost-dev` | 只有 `1.74.0.3ubuntu7` |
| `build/sapphire/CMakeCache.txt` 里的 Boost 1.74 | 旧缓存，对应文件已经不在磁盘上 |

`boost::unordered_flat_map` 因此留在对照里，不作为这条替换的依赖。官方源装 `libboost-dev` 得到的是 1.74，那个头文件不存在。

## 5. 已经做完的事

- 三处类型已经换成 `ankerl::unordered_dense::map`：`LocalMap::grids_` 是 `map<KEY, DATA_ITER, HASH_VEC>`，`VoxelSampler::voxel_map_` 是 `map<std::size_t, std::size_t>`，`GaussianVoxelMap::index_` 是 `map<VoxelKey, std::uint32_t, VoxelKeyHash>`。
- `IndexMemory` 已删。
- `residentBytes()` 用 `index_bytes()` 加上 `values().capacity() * sizeof(value_type)`，再加上 `planes_` 和 `geometry_`。换表后观测是 1240 和 6392。
- 对照数字在 `hash-map-baseline.md`。
- 没有跑 ATE。
