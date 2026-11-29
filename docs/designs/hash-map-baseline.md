# 哈希表替换前的跑分

2026-11-29 的计时记录。设计约束在 `unordered-flat-map.md`，这份只保留当次测到的数字。

## 环境

- 机器：WSL2（Linux 6.6.87），Ubuntu 22.04，AMD Ryzen 9 9950X
- 编译器：容器内 g++ 11.4.0（`Ubuntu 11.4.0-1ubuntu1~22.04`），C++17，Release（`-O3 -DNDEBUG`）。两个测试目标开了 IPO/LTO
- 构建目录：已有的 `build/sapphire`（容器内 `/workspace/src/sapphire`），Unix Makefiles，重新配置后只编了这两个测试，没有清空
- `external/ankerl/unordered_dense.h` 已经在。同一个 `sapphire_hash_map_compare_bench` 里跑了 `tsl::robin_map`、`robin_hood::unordered_flat_map` 和 `ankerl::unordered_dense::map`

## residentBytes

`GaussianVoxelMap::reserve(8)` 之后插入 1 个体素，再插入 40 个。字节数没有写死，只要求第一次大于 0、第二次不减少。

| 观测点 | residentBytes |
|---|---|
| reserve 后第一次 insert | 1112 |
| 再插入 40 个体素 | 7608 |

## 中位耗时

每种组合重复 11 次，取中位。慢不会让测试失败。三维整数键的哈希与 `VoxelKeyHash` 相同，没有标 `is_avalanching`。打包的 `size_t` 键用各容器自己的默认哈希。

`int3_neighborhood`：256000 次操作。8000 个间距为 4 的键，每个键做 27 次邻域查找（未命中为主），填到 20000 后再做 4000 次「插入配一次 erase」。

`packed_size_t`：90040 次操作。20 轮，每轮 `reserve(10000)`、按 VoxelSampler 的键公式 find/emplace、然后 `clear`。

| 容器 | 工作负载 | 操作数 | 中位耗时 | 每次操作 |
|---|---|---:|---:|---:|
| tsl::robin_map | int3_neighborhood | 256000 | 3866273 ns | 15.10 ns |
| tsl::robin_map | packed_size_t | 90040 | 29553684 ns | 328.23 ns |
| robin_hood::unordered_flat_map | int3_neighborhood | 256000 | 1008007 ns | 3.94 ns |
| robin_hood::unordered_flat_map | packed_size_t | 90040 | 154626 ns | 1.72 ns |
| ankerl::unordered_dense::map | int3_neighborhood | 256000 | 659689 ns | 2.58 ns |
| ankerl::unordered_dense::map | packed_size_t | 90040 | 245599 ns | 2.73 ns |

`tsl::robin_map` 在打包键上慢，是因为它的默认哈希是 `std::hash<size_t>`，这批键的低 15 位几乎相同。VoxelSampler 现在用的是 `robin_hood::unordered_flat_map`。

`sapphire_hash_map_contract_test` 和 `sapphire_hash_map_compare_bench` 都通过。合同测试里的 LocalMap 只插了 512 个点，没有做满 100 万容量的驱逐。

## 生产代码已换成 unordered_dense

同一容器 `sapphire_ros_dev`、同一构建目录里重编并跑了下面三个测试。哈希没有改，也没有加 `is_avalanching`。上面的对照数字保持原样。

| 成员 | 新类型 |
|---|---|
| `LocalMap::grids_` | `ankerl::unordered_dense::map<KEY, DATA_ITER, HASH_VEC>` |
| `VoxelSampler::voxel_map_` | `ankerl::unordered_dense::map<std::size_t, std::size_t>` |
| `GaussianVoxelMap::index_` | `ankerl::unordered_dense::map<VoxelKey, std::uint32_t, VoxelKeyHash>` |

`IndexMemory` 删了。它只给旧的 `tsl::robin_map` 数分配字节。`index_bytes()` 加上 `values().capacity() * sizeof(value_type)` 已经是这张表向分配器要过的字节，索引不再需要自定义 `memory_resource`，所以用的是普通 `map`，不是 `pmr` 别名。

`residentBytes()` 现在是 `sizeof(GaussianVoxelMap)`，加上索引的 `index_bytes()` 和 `values().capacity() * sizeof(value_type)`，再加上原来就在计的 `planes_`、`geometry_` 容量。合同测试观测到：

| 观测点 | residentBytes |
|---|---|
| reserve 后第一次 insert | 1240 |
| 再插入 40 个体素 | 6392 |

`sapphire_hash_map_contract_test`、`sapphire_voxelmap_io_test`、`sapphire_registration_test` 都通过。
