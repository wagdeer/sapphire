# Sapphire

激光-惯性里程计。核心库是 C++17，不依赖 ROS。`Pipeline` 自己运行这套前端：滚动体素地图上的点到平面配准、`iEskf`，以及异步子图光束平差。

[English](README.md)

## 演示

**S3E**

![S3E RViz 建图](docs/sapphire.gif)

**HILTI 2022**

![HILTI 2022 施工楼梯 RViz 建图](docs/hilti-2022.gif)

**HILTI 2023**

![HILTI 2023 RViz 建图](docs/hilti-2023.gif)

**Newer College 2020**

![Newer College RViz 建图](docs/newer_college.gif)

## 依赖

| 依赖 | 版本 |
|---|---|
| CMake | 3.16+ |
| 编译器 | C++17 |
| TBB | |
| Eigen | 3.4 |
| PCL | 1.12+ |
| OpenMP | |
| GTSAM | 4.3 |
| small_gicp | 1.0.1 |
| spdlog | |
| toml++ | 3.4，没有会自动下载 |

用 ROS 时，直接用封装仓库里的 Dockerfile。两个镜像里都有 Eigen、PCL、OpenMP、spdlog、GTSAM 和 small_gicp。Noetic 镜像还会装上 toml++ 3.4。Humble 镜像没有，缺的时候由 CMake 下载。

- [sapphire_ros1](https://github.com/wagdeer/sapphire_ros1)：ROS 1 Noetic，`docker/Dockerfile`
- [sapphire_ros2](https://github.com/wagdeer/sapphire_ros2)：ROS 2 Humble，`docker/Dockerfile`

只在 Ubuntu 22.04 上编译核心库：

```bash
sudo apt update
sudo apt install -y build-essential cmake git software-properties-common \
  libeigen3-dev libpcl-dev libomp-dev libspdlog-dev libtbb-dev
sudo add-apt-repository -y ppa:borglab/gtsam-release-4.3
sudo apt install -y libgtsam-dev
```

这几个包对应 Eigen 3.4、PCL 1.12、OpenMP、spdlog、TBB 和 GTSAM 4.3。

small_gicp 1.0.1：

```bash
sudo rm -rf /tmp/small_gicp
git clone --depth 1 --branch v1.0.1 https://github.com/koide3/small_gicp.git /tmp/small_gicp
cmake -S /tmp/small_gicp -B /tmp/small_gicp/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF \
  -DBUILD_EXAMPLES=OFF \
  -DBUILD_BENCHMARKS=OFF \
  -DBUILD_WITH_MARCH_NATIVE=OFF
cmake --build /tmp/small_gicp/build -j"$(nproc)"
sudo cmake --install /tmp/small_gicp/build
```

## 编译

```bash
git clone https://github.com/wagdeer/sapphire.git
cd sapphire
cmake -S . -B build
cmake --build build -j"$(nproc)"
```

跑测试：

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build -j"$(nproc)"
cmake --build build --target test
```

## 安装

```bash
cmake --install build --prefix /opt/sapphire
```

把 `/opt/sapphire` 加到 `CMAKE_PREFIX_PATH`，然后 `find_package(sapphire REQUIRED)` 并链接 `sapphire`。

## ROS

把核心和封装放在同一个工作空间。封装会直接编译旁边的 `sapphire`。

```text
ws/src/
├── sapphire/
└── sapphire_ros1/    或 sapphire_ros2/
```

传感器配置在 `cfg/`。公开数据集的回放步骤见 [docs/DATASET_REPLAY.md](docs/DATASET_REPLAY.md)。

## 致谢

- [DLIO](https://github.com/vectr-ucla/direct_lidar_inertial_odometry)：管线与子图
- [small_gicp](https://github.com/koide3/small_gicp)：体素 KdTree 与并行排序
- [GTSAM](https://github.com/borglab/gtsam)：子图 ISAM2

## 许可证

MIT.

## 配置

从 `cfg/` 载入一份传感器配置，再传给 `sapphire::Pipeline`。参数按 `[io]`、`[odometry]`、`[submap]`、`[pgo]`、`[sensor.lidar]`、`[sensor.imu]` 等模块分组。`io.map_directory` 指定落盘根目录，省略时使用系统临时目录，通常为 `/tmp`。每次启动创建一个 `年月日-时分秒_配置文件名` 子目录。非空的 ROS 启动参数 `map_directory` 优先。分组配置默认重力对齐输出，近期图反馈 BA 默认关闭。

`odometry.voxel_size` 下采样去畸变后的扫描。`odometry.crop_box` 去掉机体回波。`methodB.max_range_m` 是前端可选的远距上限，0 表示关闭。`methodB.map_range_m` 是封存子图的取点范围。`pgo.map_voxel_size` 是全局地图的体素。停止送入传感器数据后调用 `finishMapping()`，再读取最终轨迹或地图。

点到平面关联使用滚动体素地图和 `iEskf`。建图线程用激光惯性 BA 优化子图，压缩已通过边界检查的子图，并用该子图自己的 iSAM2 处理回环。重访时，前端可以读取后台发布的已验证历史平面。库保持 C++17，前端使用 TBB。
