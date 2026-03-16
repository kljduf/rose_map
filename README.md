本项目基于https://github.com/hyheiyue/rose_map.git更改git

# ROSE-MAP
* rose: 玫瑰
* rose_map 方位图
___
本项目的 map 不但可为机器人引导“方向”(rose_map)也具有玫瑰花瓣“层层”的特点

## 配置参数说明
下面将 `config/rose_map.yaml` 中常用参数按功能模块分组并说明其在代码中的作用与对应位置（函数/类）。所有路径均相对于本包。

### 顶层参数
- `odom_topic`：里程计话题名称；`RoseMapNode::odomCallback` 订阅并用来调用 `rose_map_->setOrigin` 更新地图原点。
- `robot_frame`：机器人坐标系名称（配置中存在，但源码中未直接使用，可能是保留或备用字段）。
- `log_time`：开启时间/性能统计，影响 `RoseMap::log_time_`，用于打印统计信息。
- `pointcloud_topic`：点云输入话题，`RoseMap` 在构造函数中订阅（`rose_map.pointcloud_topic`）。
- `target_frame`：目标参考坐标系（如 `map`），在 `RoseMap::pointCloudCallback` 中用于将点云变换到统一坐标系。
- `sensor_frame`：传感器坐标系名（如 `front_mid360`），用于通过 TF 查询传感器原点（见 `RoseMap::pointCloudCallback` 中 `lookupTF(target_frame_, sensor_frame_, ...)`），并作为射线起点插入点云时使用。
- `max_update_rate`：地图更新频率上限，`RoseMap::max_update_dt_ = 1.0 / max_update_rate`，控制 `updateThread` 的周期。

### 输出与计算开关（用于减少不必要计算）
（对应文件：`include/rose_map/rose_map.hpp`、`src/rose_map.cpp`）

输出开关（创建 publisher + 发布数据）：
- `rose_map.outputs.occ_map_out`：是否发布 `occ_map_out`（PointCloud2，3D 占据点云）。
- `rose_map.outputs.acc_map_out`：是否发布 `acc_map_out`（PointCloud2，2D 通行/阻塞点云）。
- `rose_map.outputs.esdf_out`：是否发布 `esdf_out`（PointCloud2，ESDF 距离场采样）。
- `rose_map.outputs.acc_grid`：是否发布 `acc_grid`（OccupancyGrid，2D 栅格）。

计算开关（控制重计算链路）：
- `rose_map.compute.esdf`：是否计算 ESDF。
	- `true`：每次 `updateThread` 周期调用都会执行 `ESDF::update()`（包含 `rebuildSigned()`）。
	- `false`：跳过 ESDF 重建，仅执行 `AccMap::update()`（仍可正常输出 `acc_map_out` / `acc_grid`），显著降低 CPU。

---
### occ_map（3D 占据栅格）
（对应文件：`include/rose_map/occ_map.hpp`、`src/occ_map.cpp`）
- `origin`：地图中心世界坐标（`OccMap::occ_map_info_.origin`）。
- `size`：地图三维大小（米），决定栅格数量（`occ_map_info_.nx/ny/nz`）。
- `voxel_size`：体素大小（米），用于坐标/索引转换（`worldToKey3D` / `key3DToWorld`）。
- `log_hit`：命中时 log-odds 增量（应用于 `OccMap::commitHits`）。
- `log_free`：空闲时 log-odds 增量（负值，应用于 `OccMap::commitFree`）。
- `log_min` / `log_max`：log-odds 的下限/上限，避免数值发散。
- `occ_th`：判定为占据的阈值，`OccMap::isOccupied` 用到（log_odds > occ_th）。
- `min_shift`：地图平移阈值（像素/体素），`OccMap::setOrigin` 中若移动小于该值则不滑窗以避免频繁滑动。
- `timeout`：超时（秒），若体素最近更新时间距离当前超过 timeout，则视为空闲（`isOccupied` 中判定）。
- `unknown_is_occupied`：当索引越界（map 外）时是否视为占据（`isOccupied` 的返回策略）。
- `use_ray`：是否执行射线投射以更新自由体素（`OccMap::insertPointCloud` 中控制 raycast 部分）。
- `max_ray_range`：射线投射最大范围（米），用于限制 `ddaRaycastKernel` 的步数，避免过远更新。

实现要点：点云被转换到 `target_frame` 后，按体素索引统计命中（hit buffer）并并行做 DDA 射线投射更新 free buffer，最后 `commitHits` / `commitFree` 更新 log-odds。

---
### acc_map（2D 可通行/阻塞栅格）
（对应文件：`include/rose_map/acc_map.hpp`、`src/acc_map.cpp`）
AccMap 在 OccMap 基础上将 3D 占据投影到一个 2D 网格，用于快速判定地面可通行性并发布 `OccupancyGrid` 或点云。

- `origin`：2D 网格中心世界坐标（`acc_map_info_.origin`）。
- `size`：2D 网格范围（米），控制 `acc_map_info_.nx/ny`。
- `voxel_size`：2D 网格分辨率（米）。
- `origin2base`：从设置的原点到机器人基座的高度偏移（`AccMap::updateRoboBase` 中使用），用于估算机器人基座高度。
- `min_diff_z`：高度差阈值，用于判断体素与机器人基座高度是否接近，从而决定是否可通行（`AccMap::isPassableCached`）。
- `min_block_count`：某 2D 单元上被判为阻塞的最小 3D 占据体素数（`AccMap::update` 中计数 `block_cnt`）。
- `block_ratio`：替代或叠加 `min_block_count` 的阻塞比例判定（占据体素数 / 总体素数 >= block_ratio 则判为阻塞）。
- `kernel_size`：OpenCV 形态学内核大小（`AccMap::applyMorphology`），影响闭运算/腐蚀膨胀等操作对地图的平滑程度。
- `dilate_iter`：膨胀迭代次数（`applyMorphology`），用于扩大障碍以考虑安全边界。
- `use_static_map`：是否加载 ROS 地图 YAML（`AccMap::loadRosMapYaml`），加载后会把静态地图作为掩膜与实时观测融合。
- `static_map_path`：静态地图 YAML 路径，YAML 中需包含 `image`、`resolution`、`origin` 字段（见 `loadRosMapYaml` 的解析）。

实现要点：
- `AccMap::update` 先调用 `OccMap::update` 获取占据体素列表，再统计每个 2D 单元被阻挡的 3D 体素数，根据阈值或比例判断阻塞。若配置了静态地图则进一步使用静态掩膜覆盖。
- 使用 OpenCV 做形态学处理（medianBlur、MORPH_CLOSE、dilate、threshold）以去噪和平滑边界。

---
### esdf（带符号距离场）
（对应文件：`include/rose_map/esdf.hpp`、`src/esdf.cpp`）
- `use_diagonals`：是否在传播距离时使用对角邻居（8 邻域）而非仅 4 邻域（`ESDF::propagateKeyDistanceFieldTwoPass`）。启用会得到更精确但计算稍慢的距离场。

实现要点：在 2D acc 网格上分别计算“到占据的距离”和“到自由的距离”，再做差值得到带符号距离场（`esdf_ = dist_to_occ_ - dist_to_free_`）。使用 TBB 并行以加速计算。

---
## 如何使用与调参建议
- 若希望地图更精细，减小 `voxel_size`（注意计算与内存开销）。
- 若想更稳定的 2D 障碍，调大 `kernel_size` 或 `dilate_iter`；若需要更敏感的障碍检测，可降低 `block_ratio` / `min_block_count`。
- 若不需要自由空间更新或想要更快插入，可将 `occ_map.use_ray` 设为 `false`（不过失去 free-cell 的信息）。
- 对于路径规划，建议开启 `esdf.use_diagonals` 以获得更平滑的距离梯度。

---
如果需要，我可以把 README 中每个参数再补上示例值、默认值以及影响范围的图示（几张小图或表格），或把参数文档转换为 YAML 注释嵌入 `config/rose_map.yaml`。