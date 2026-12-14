# P6 在双区模拟地库中的全局规划

在 20 组固定起终位姿上独立运行三轮，**60 次请求全部精确通过**。同一组各轮的路径点、航向和文件哈希一致。这里保存了地图、生成器、首轮轨迹和全部请求的计时。

[交互式路线对照](https://doribelove.github.io/garage-b/) · [10 页 PDF](report/garage-b.pdf) · [20 组结果](results/queries.csv) · [60 次请求](results/runs.csv) · [规划器代码](../../3YDL3-V13-P6-delivery/README.md)

![模拟地库中的 20 条路径](results/routes.png)

底图旋转 90° 便于横向查看。空心圆为起点，实心圆为终点。左区和右区各 5 组区内任务，另有 10 组跨区任务。蓝色和橙色路径分别使用上、下斜通道，各 5 组。

## 先看结果

| 指标 | 实测值 | 统计范围 |
|---|---:|---|
| 请求耗时 P50 / P95 / P99 | 0.692 / 1.015 / 1.112 s | 60 次，含同步和终验，排除地图加载、服务启动与导出 |
| 进程树 CPU 时间中位数 | 0.590 s | 60 次 |
| 进程树峰值 RSS 中位数 | 722.0 MiB | 60 次 |
| 总长度 / 单条长度中位数 | 2,884.39 / 118.24 m | 每组取首轮，共 20 条 |
| 最小采样净空 | 0.110 m | A2B-12，按车体外廓到占据格或未知格计 |
| 最大连续曲率上界 | 2.499645 m⁻¹ | A2B-05，限值为 2.50 m⁻¹ |
| 标注车道内里程占比 | 87.7% | 按 20 条中心线长度加权 |

![19 号路径在两个版本中选择了不同通道](results/case19.png)

第 19 组是最长的跨区路线。蓝色 P6 路线长 296.15 m，橙色早期版本路线长 302.01 m。第 13 组则比早期版本长 15.82 m。交互报告支持叠加 L1 引导、L2 参考、最终曲线、车道和最小净空位置。早期对照为同图的 `3D-V1-r2-stable`，各自测试条件见报告第 4 页。

## 复核已发布的数据

在仓库根目录运行，第一条命令仅使用 Python 3.8+ 标准库。第二条使用 Node.js 22 验证标注车道的连通性。

```bash
python3 examples/p6_garage_b/verify_results.py
node examples/p6_garage_b/map/check.mjs
```

脚本核对地图与任务哈希、20 条轨迹的端点、中心点所在栅格、路径长度、原始 NumPy 文件哈希、60 次记录与分位数。连续曲率证书、完整车体扫掠和 Nav2 一致性确认来自原规划器。离线复核时读取已记录的验收结果。

| 文件 | 内容 |
|---|---|
| [地图 YAML](map/garage_3w_b.yaml) 与 [PGM](map/garage_3w_b.pgm) | 在同一目录下使用，可由 Nav2 地图服务加载 |
| [原始方向预览](map/garage_3w_b.png) 与 [横向预览](map/preview.png) | 分别为原始栅格和旋转后的视图 |
| [车道掩膜](map/aisles.pgm) 与 [几何标注](map/geometry.json) | 白色为车道，标注采用原始图像左上角像素坐标 |
| [queries.json](queries.json) | 冻结的 20 组 `[x_m, y_m, yaw_rad]`，坐标系为 map |
| [results/paths](results/paths) | 每条路径一份全精度 CSV。三轮完全相同，因此仅存一份 |
| [results/summary.json](results/summary.json) | `all` 按 60 次计，`unique` 按首轮 20 条计，`old` 为早期对照 |
| [报告 HTML](report/index.html) | 单文件，下载到本地后可离线查看 |

CSV 中的 `path` 指向本目录内的路径文件，`sha256` 对应原始 NumPy 轨迹。耗时字段以毫秒计，部分子项包含于上级计时。`k_bound` 为连续曲率上界。`gap_m` 沿导出点列按不超过 0.025 m 和 5° 的步长插值测量。`ratio` 是最终长度与全图八邻域 A* 参考长度之比。参考解按车体外接圆加半格对角线筛格，禁止穿角，未约束起终航向。

## 生成模拟地库

生成器使用固定随机种子合成场景和激光扫描，不需要现场地图。图幅为 2,251 × 7,124 格，每格 0.05 m，占地范围 112.55 × 356.20 m。两条斜通道宽约 5.9 m 和 6.1 m。场景含 195 辆停放车辆、246 根立柱、39 个交叉区域和 3,908 个扫描位置。

以下命令从仓库根目录运行，将文件写入临时目录。已在 Ubuntu 22.04、GCC 和 OpenCV 4.5.4 上验证地图、掩膜及几何标注与本仓库逐字节一致。

```bash
demo=examples/p6_garage_b
work=$(mktemp -d)
g++ -std=c++17 -O2 "$demo/map/garage.cpp" -o "$work/garage" $(pkg-config --cflags --libs opencv4)
(cd "$work" && ./garage)
for name in garage_3w_b.pgm aisles.pgm geometry.json; do
    cmp "$demo/map/$name" "$work/$name" || exit 1
done
```

白色表示自由空间，灰色表示未知，黑色表示障碍。规划器只接收静态地图与起终位姿。车道掩膜只用于分析。连通性脚本在掩膜上模拟封路，单独关闭任一条斜通道时测试点仍连通，同时关闭两条时断开。该检查与动态重规划实验分开。

## 重新运行规划器

[交付版 P6](../../3YDL3-V13-P6-delivery/RUNNING.md) 使用 `p6 / H-I`，固定算法提交 `d8c01c5a`。L1 通过自由空间粗图引导选路，L2 使用 EventDStar 和 NativeIncrementalState，本批搜索分辨率为 0.15 m。L3 在有序凸走廊内使用三次 B 样条与信赖域 SQP，子问题由 Clarabel 求解。0.53 × 0.45 m 外廓、最小转弯半径 0.40 m。每个请求总预算 30 s，L3 预算 15 s。起终位姿各有 0.20 m 和 30° 恢复容差，本批未启用容差恢复。

运行需要 **Linux x86_64、Python 3.10、ROS 2 Humble、匹配的 Nav2、外部 P6 运行环境和 V12 回归工具基座**。后两项来自原项目的[依赖清单](../../3YDL3-V13-P6-delivery/docs/DEPENDENCIES.json)，未随本示例分发。已有环境的用户可以在仓库根目录设置 `P6_BASE_ENV` 为可信的运行基座 Bash 脚本路径，`V12_BENCH` 为包含 `tools/crossmap_inputs.py` 的基座根目录，然后执行以下命令。

```bash
python3 -B examples/p6_garage_b/run_planner.py \
  --bench-source "$V12_BENCH" --runtime-env "$P6_BASE_ENV" \
  --output "$PWD/garage-replay" --cpu 14 --domain 88 --rounds 3
```

使用新的输出目录，按机器情况选择可用的逻辑 CPU 和空闲 ROS 域。可加 `--queries A2B-18 A2B-19` 只复测部分任务。脚本接入原生地图注册接口，每轮重新启动服务，在输出目录保存请求、路径、进程清理记录和 `replay.json`。当前仓库保留的[早期 V11-r4 示例](../3ydl3_garage_b/README.md)使用另一张地图和另外 10 组任务。

**发布复核**　用本目录脚本和公开交付包重新运行三轮，60 次精确通过，60 份轨迹哈希全部与原实验一致。复核批次请求耗时 P50 / P95 为 0.600 / 0.941 s。上方表格、报告和简历沿用原始实验批次，计时随运行环境变化。
