# pcd2pgm

基于 ROS2 和 PCL 的离线 PCD/PLY 到 PGM/OccupancyGrid 转换工具。当前版本保留原有输入参数、发布 topic 和 `map_saver_cli` 保存流程，同时参考 traversability layer 的思路，增加面向足式/人形机器人的 2.5D 可通行性地图生成方式。

## 功能
- 注意！！！点云地图一定要做平面确认，即修改坐标系平面的z轴朝向，建议使用cloudcompare的平面工具。同时，拼接点云可能存在在一个z轴有2个值的现象，这会导致costmap的生成存在问题
- 读取指定 `.pcd` 或 `.ply` 点云文件。
- 发布滤波后的预览点云到 `pcd_cloud`。
- 发布 `nav_msgs/OccupancyGrid` 到配置的 `map_topic_name`，默认 `map`。
- `terrain_mode: true` 时按地面高度、障碍密度、坡度、高差和离线膨胀生成 PGM。
- `terrain_mode: false` 时保留原始高度切片占用栅格生成方式。
  当前坡面补偿做成开关参数slope_compensation_enabled_，默认开启：用邻域地面高度拟合绝对局部平面，坡度来自这个平面，而“台阶高度差”改成当前栅格相对该平面的残差。这样即使当前栅格只有障碍顶部回波，也不会把障碍顶部直接当作地面；斜坡上的连续高度变化也不会再被当台阶。
  现在替换坡度/高差计算块。新逻辑会先尝试局部平面拟合，邻居不够时才回退到原来的 8 邻域直接差分。
## 人形机器人地形模式

地形模式不再简单把某个 Z 高度切片内的点全部投影为障碍，而是按栅格做可通行性分析：

1. `z_filter_mode: auto` 时不过滤全局绝对 Z，保留有限点云；`absolute` 时才使用 `analysis_z_min` 到 `analysis_z_max`。
2. 每个栅格用 `ground_percentile` 或 Z 层聚类估计局部地面高度，减少噪点和拼接重影影响。
3. 在局部地面上方 `robot_body_height` 范围内统计障碍候选比例，避免把远高于地面的点直接当作地面障碍；高于 `max_step_height` 的点用于硬障碍比例判断，较低障碍使用候选点比例生成灰度软代价。
4. 用邻域地面高度拟合绝对局部坡面，先得到整体坡度，再用当前栅格相对该平面的残差高度差判断台阶/障碍；这对只有顶部回波的低矮障碍尤其重要，高于 `robot_body_height` 的孤立顶部回波则不参与该残差判定。
5. 对小面积无观测栅格按 `hole_fill_mode` 保持未知、填中间代价或做反距离插值补全。
6. 按 OccupancyGrid 标准输出 `-1/0..100`：`-1` unknown，`0` free，`100` occupied，中间值为灰度代价。
7. 对占用栅格执行 `obstacle_inflation_radius` 离线膨胀，保存 PGM 的方式不变。

默认的 `auto` 模式适合厂区中 U 型地面、不同方向的坡面以及门槛两侧高度不同的区域。坡度、高差和障碍高度都在局部地面坐标上计算，因此不要求整张厂区地图落在同一个绝对 Z 高度窗口内。

参考项目：https://github.com/ypat999/dog_slam/tree/main/LIO-SAM_MID360_ROS2_PKG/ros2/src/traversability_layer

## 编译

先确认安装了 Nav2 map server，保存 PGM 需要用到它：

```bash
sudo apt install ros-${ROS_DISTRO}-nav2-map-server
```

```bash
cd ~/FLIO_Nav_ground/nav_ws
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
colcon build --symlink-install --packages-select pcd2pgm
source install/setup.bash
```

## 运行

在 `config/pcd2pgm.yaml` 中设置输入点云：

```yaml
input_file: /home/blacklily/Documents/fused_clean.pcd
```

或：

```yaml
input_file: /home/blacklily/Documents/fused_clean.ply
```

```bash
ros2 launch pcd2pgm pcd2pgm_launch.py
```

确认 `/map` 已经发布：

```bash
ros2 topic echo /map --once
```

另开一个终端保存栅格地图，`-f` 后面写实际文件名前缀，不要带 `< >`：

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/test_map
```

成功后会生成：

```text
~/maps/test_map.pgm
~/maps/test_map.yaml
```

上述命令默认订阅 `/map` topic。若修改了 `map_topic_name`，例如改成 `terrain_map`，保存时需要重映射：

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/test_map --ros-args -r map:=/terrain_map
```

## 参数

默认配置位于 `config/pcd2pgm.yaml`，每个参数都已在 YAML 中注释。常用调参项如下：

| 参数 | 作用 |
| --- | --- |
| `input_file` | 输入点云路径，支持 `.pcd` 和 `.ply` |
| `terrain_mode` | 是否启用人形机器人可通行性 PGM 生成 |
| `z_filter_mode` | `auto` 使用局部地面相对高度，不做全局 Z 裁剪；`absolute` 使用固定 Z 范围 |
| `analysis_z_min`, `analysis_z_max` | `absolute` 模式下地形分析使用的全局 Z 范围；`auto` 模式忽略 |
| `ground_estimation_method` | 地面估计方式，`upper_densest` 适合过滤下方重影层 |
| `ground_percentile` | 地面高度估计分位数 |
| `ground_cluster_tolerance` | Z 聚类间隔，用于分离上下两层拼接重影 |
| `max_step_height` | 最大可跨越高度差，超过后标记占用 |
| `robot_body_height` | 地面上方障碍检测高度范围 |
| `obstacle_ratio_threshold` | 高障碍硬判定比例阈值；低障碍使用该阈值归一化候选点比例生成软代价 |
| `low_obstacle_lethal_height` | 低矮物体/局部高差 lethal 高度，`0` 表示保持软代价并允许低台阶通过 |
| `max_slope_traversable` | 最大可通行坡度，单位 deg |
| `slope_compensation_enabled` | 是否启用局部坡面补偿台阶检测 |
| `slope_fit_radius` | 局部坡面拟合半径，单位栅格 |
| `min_slope_fit_neighbors` | 局部坡面拟合所需最少有效邻居 |
| `allow_low_step_slope_bypass` | 低矮台阶是否绕过坡度致命判定 |
| `low_step_slope_bypass_height` | 低矮台阶坡度绕过高度，`0` 表示使用 `max_step_height` |
| `step_cost_max` | 非致命可通行代价上限，建议小于 `65` |
| `hole_fill_mode` | 空洞处理模式：`unknown`、`cost`、`interpolate` |
| `hole_fill_radius` | `cost` 模式下内部空洞搜索半径，单位栅格 |
| `hole_fill_min_neighbors` | `cost` 模式下判定内部空洞所需的最少有效邻居 |
| `hole_fill_cost` | `cost` 模式下填入的中间代价，会被限制到 `step_cost_max` 以内 |
| `interp_search_radius` | `interpolate` 模式下小洞插值半径，单位栅格 |
| `obstacle_inflation_radius` | 离线障碍膨胀半径，单位栅格 |
| `map_resolution` | 输出地图分辨率 |
| `map_topic_name` | OccupancyGrid 输出 topic，默认 `map` |

## 调参建议

- 室内有天花板误判时，增大 `robot_body_height` 不能解决问题，应确保 `analysis_z_max` 不低于机器人高度，但障碍判断主要依赖地面上方 `robot_body_height` 内的点。
- 地图过于保守时，适当增大 `max_step_height`、`max_slope_traversable`，或减小 `obstacle_inflation_radius`。
- 台阶/坡道被误判为可通行时，减小 `max_step_height` 或 `max_slope_traversable`。
- 原始点云有空洞时，优先使用 `hole_fill_mode: cost`，它只给被有效栅格包围的内部空洞填中间代价，不会把地图外侧大面积未知区域直接变成可通行。
- 希望空洞继续被导航系统当成未知区域时，使用 `hole_fill_mode: unknown`。
- 希望小洞按周围地形估计高度时，使用 `hole_fill_mode: interpolate`，再调 `interp_search_radius` 和 `min_interp_neighbors`；如果插值导致未知区域过多变为可通行，减小半径或增大邻居数。
- 多段拼接点云在地面下方出现重影层时，使用 `ground_estimation_method: upper_densest`，并把 `ground_cluster_tolerance` 设得略小于两层重影的 Z 间距。
- 厂区存在 U 型地面、长距离坡道或门内外高程差时，使用 `z_filter_mode: auto`；不要为了覆盖低处区域继续无限增大固定的 `analysis_z_min/max`。
- `thre_z_min/max` 只控制 `pcd_cloud` 预览点云，`absolute` 模式才生效；它们不会代替局部地面估计。
- 门内没有点云观测时，Z 模式无法凭空生成地面，应配合 `hole_fill_mode: interpolate` 补小洞，或使用实际扫描到门内地面的点云；门框和墙体仍应由障碍高度、障碍膨胀和机器人 footprint 约束。

## U 型地面和门内区域

固定的 `analysis_z_min/max` 是全局坐标系下的裁剪窗口。厂区地面如果沿不同方向倾斜，或 U 型通道两端和中部高度差较大，固定窗口可能造成两类问题：低处/高处地面在进入分析前就被删掉，或者为了覆盖它们而把墙体、设备和其他高处点全部放进同一窗口。

推荐配置：

```yaml
terrain_mode: true
z_filter_mode: auto
ground_estimation_method: upper_densest
slope_compensation_enabled: true
hole_fill_mode: interpolate
```

此模式先保留点云，再按 XY 栅格估计各自的地面高度。`robot_body_height`、`max_step_height` 和 `obstacle_min_height` 都是“相对当前栅格地面”的高度参数，所以门外坡面、门槛和门内地面可以处在不同绝对 Z 高度。`analysis_z_min/max` 和 `thre_z_min/max` 仍保留用于排查异常点或明确需要固定裁剪的场景，只需将 `z_filter_mode` 改为 `absolute`。

## 空洞填充

点云稀疏或拼接不完整时，PGM 中无点区域会输出为 `-1 unknown`。如果这些洞出现在已观测区域内部，规划时可能表现为断裂或局部绕行。当前提供三种处理方式：

```yaml
hole_fill_mode: cost
hole_fill_radius: 3
hole_fill_min_neighbors: 8
hole_fill_cost: 45
```

`cost` 模式会在输出地图后扫描 unknown 栅格；如果某个 unknown 栅格在 `hole_fill_radius` 半径内有足够多的有效邻居，就认为它是内部空洞，并写成 `hole_fill_cost`。这个值建议保持在 `35~55`，通常低于 `65`，这样保存 PGM 时不会被默认 occupied 阈值写成黑色障碍。

如果你的规划器希望严格避开所有无观测区域，设为：

```yaml
hole_fill_mode: unknown
```

如果空洞很小，并且希望根据周边坡面继续计算可通行代价，设为：

```yaml
hole_fill_mode: interpolate
interp_search_radius: 3
min_interp_neighbors: 4
```

`interpolate` 会先估计空洞处的地面高度，再参与坡度/高差代价计算；它更适合连续地面上的小缺点，不适合大面积未扫描区域。

## 低矮台阶误判排查

低矮台阶显示成不可达边界或完全漏检通常有四个原因：

1. 台阶边缘的局部坡度过大。栅格分辨率为 `0.10m` 时，`0.10m` 高台阶在相邻栅格上的坡度约为 `45deg`，可能超过 `max_slope_traversable`。
2. 保存 PGM 时，`map_saver_cli` 默认会把高占用概率栅格保存为黑色占用。非致命代价如果设置到 `95`，看起来也会像不可通行障碍。
3. 台阶本身在斜坡上时，原始相邻高度差包含了坡面的连续抬升，需要启用坡面补偿。
4. 障碍顶部遮住了同一栅格的地面回波。旧算法会把顶部回波作为当前栅格地面，新的实现改为用邻域地面拟合绝对局部平面，再计算当前栅格残差。

推荐配置：

```yaml
max_step_height: 0.24
slope_compensation_enabled: true
slope_fit_radius: 2
min_slope_fit_neighbors: 5
allow_low_step_slope_bypass: true
low_step_slope_bypass_height: 0.0
step_cost_max: 60
```

这表示：先用邻域地面拟合绝对局部坡面，连续斜坡的高度变化会被扣除；再用当前栅格相对坡面的残差高度判断台阶。高度不超过 `max_step_height` 的低矮台阶不会因为局部坡度过大直接变成 `100` 占用，而是输出不超过 `step_cost_max` 的可通行高代价。`step_cost_max` 建议小于 `65`，避免保存 PGM 时被默认 occupied 阈值当成黑色障碍。

如果斜坡上台阶仍被误判为边界，优先调整：

```yaml
slope_fit_radius: 3
min_slope_fit_neighbors: 8
height_cost_start: 0.05
```

`slope_fit_radius` 越大，越能估计整体坡面，但太大会抹平真实台阶；一般在 `2~3` 之间调。
