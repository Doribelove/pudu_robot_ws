# W8G

W8G 在当前车辆起姿、参考走廊、障碍栅格和已扫掩膜上，求一条最长 5 m 的清扫路径。它用曲率样条表示后轴路线，按当前帧的清扫需求调整权重。前方可以直接扫全时倾向走直，切弯会漏扫或靠近障碍时倾向沿弯走。每次调用独立求解。

## 编译和调用

需要 C++17、CMake 3.16 以上、Eigen3 和 nlohmann_json。以下命令从本目录执行。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/w8g scene.json mask.json
```

也可在 CMake 工程中通过 `add_subdirectory(W8G)` 和 `target_link_libraries(your_target PRIVATE W8G::core)` 调用。C++ 入口为 `w8g::plan(scene, mask)`。用 `cover::load_scene` 加载文件，或填充 `cover::Scene` 后调用 `cover::prepare` 建立几何索引，再用同一场景构造 `cover::history::BrushGrid`。[接口](src/w8g.hpp)

## 输入和输出

两份 JSON 描述文件使用同一世界坐标系，长度单位 m、航向单位 rad、曲率单位 1/m。栅格文件路径相对于各自的描述文件解析。

| 描述文件 | 字段 | 含义 |
|---|---|---|
| scene.json | `start`、`stations`、`anchors`、`seed_kappa` | 起姿为 `[x,y,theta,kappa]`，末项可省。后三个数组等长，分别为从 0 递增的求解里程、对应参考线里程和初始曲率。 |
| scene.json | `ref`、`branches` | 每个参考点为 `[s,x,y,theta,lower,upper,side,branch]`。左右横向界以 m 表示，清扫侧取 +1 或 −1，分支下标从 0 开始。每条轮廓分支是一串 `[x,y]`。 |
| scene.json | `circles`、`kappa_max`、`brush_forward`、`brush_lateral` | 各车身圆为后轴坐标系的 `[x,y,r]`。后三项可配置，默认分别为 1/0.35、0.267、0.20。 |
| scene.json | `grid` | 包含 `rows, cols, resolution, origin_x, origin_y, row_order, file, occupancy_file`。后两项指向原生 float32 有符号距离场和 uint8 占据格，障碍格非零。行序可为 `bottom_up` 或 `top_down`。 |
| mask.json | `rows, cols, row_order, file, work_polygon, brush_width_m` | 掩膜与障碍图空间配准，行序为 `bottom_up`，每格一字节，非零表示已扫。作业区用世界坐标多边形给出，刷宽用 m 表示。 |

CLI 向标准输出写入 JSON。成功时，`path` 的每行为 `[x,y,theta,s]`，`choice` 说明实际发布分支。`primary_weights` 给出主求解器各站权重。`clearance_guard_triggered` 和 `guard_w7s_fraction` 记录近障检查及同帧备选占比。规划无解时返回 `ok=false`、原因码和空路径。输入格式错误时报错并以状态码 2 退出。

## 求解链

1. 用至多 12 个系数表示随里程变化的曲率，由当前起姿积分得到路线。先用六项几何代价、局部拟合和全协方差 CMA 生成本帧候选。
2. 沿参考线用 1.5 m 的弦估计走直时的刷条覆盖和车身净空。由此调节转向、刷具、平顺和参考位置权重。主解加强横向引导，从合格路线再做最多 8 步受约束精修。
3. 发布前复核多圆连续扫掠、曲率和走廊。靠障时优先选择还能通过 2 mm 扩圆检查的解，必要时尝试当帧备选及曲率系数插值。2 mm 是选路余量，最终的硬碰撞检查使用输入车身圆。

[求解入口](src/w8g.cpp) · [权重函数](src/adaptive_brush.cpp) · [可行精修与近障选路](src/straight_priority.cpp) · [连续碰撞校验](src/cover_cost.cpp)
