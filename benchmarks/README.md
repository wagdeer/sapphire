# NCLT 回放

在仓库根目录构建回放程序，然后指定一条 NCLT 序列的原始雷达和 IMU 文件。程序只走当前的 Method B 管线，从空图启动。配置是 `cfg/nclt.toml`。地图目录由程序写到输出目录下的 `submaps/`，不从 TOML 读取。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DSAPPHIRE_BUILD_BENCHMARKS=ON
cmake --build build --target sapphire_nclt_replay -j4
benchmarks/run_nclt_ab.sh build/sapphire_nclt_replay /data/hits.bin /data/ms25.csv /tmp/nclt-replay
```

`run_nclt_ab.sh` 的名字保持不变。它只跑这一次回放，输出在 `/tmp/nclt-replay/replay`。

`events.csv` 保存逐帧耗时，`online.tum` 与 `mapped.tum` 分别是在线与最终轨迹。`memory.csv` 记录在线结束、地图导出前后和轨迹导出结束时的 RSS 与累计峰值。`revisits.log` 记录采用的历史约束与验证结果。

`method_b.csv` 和 `method_b.md` 是旧的 A/B 对照，只作历史记录，不是当前结果表。
