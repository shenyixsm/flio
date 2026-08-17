# flio_mapping 地图滚动与保存机制总结

## 结论

当前 `flio_mapping` 同时存在两套点云数据：

1. `ikdtree`：用于 FAST-LIO2 的 scan-to-map 配准，是滚动的局部地图。
2. `pcl_wait_pub`：用于 `/Laser_map` 发布和 `/map_save` 保存，是按定时器累加的扫描点云缓存。

因此，长距离移动时，`ikdtree` 会遗忘已经离开局部窗口的历史点；但当前 `/map_save` 并不直接保存 `ikdtree`，而是保存 `pcl_wait_pub`。保存出来的 PCD 不完整，主要还可能来自定时采样和保存逻辑本身。

## 1. `ikdtree` 的滚动局部地图

相关代码：

```text
src/flio_mapping/src/laserMapping.cpp
  lasermap_fov_segment()
  points_cache_collect()

include/ikd-Tree/ikd_Tree.cpp
  Delete_Point_Boxes()
```

`lasermap_fov_segment()` 首先以初始雷达位置为中心建立一个立方体地图窗口。当雷达接近窗口边界时，窗口沿运动方向移动，同时调用 `ikdtree.Delete_Point_Boxes()` 删除后方点云。

当前 `mid360.yaml` 参数为：

```yaml
cube_side_length: 1000.0
mapping:
    det_range: 100.0
```

代码中的边界阈值是：

```text
MOV_THRESHOLD * DET_RANGE = 1.5 * 100 = 150 m
```

每次窗口移动距离约为：

```text
max((1000 - 2 * 1.5 * 100) * 0.5 * 0.9, 100 * (1.5 - 1))
= max(315, 50)
= 315 m
```

也就是说，机器人长距离移动后，后方区域会被从 `ikdtree` 删除。这个地图主要服务于当前位姿估计，并不是永久全局地图，也没有回环闭环机制。

被删除的点没有被额外归档。`points_cache_collect()` 虽然调用了 `acquire_removed_points()`，但获取到的点只存放在局部变量中，随后直接丢弃。

## 2. 当前 `/map_save` 的实际数据流

当前保存流程如下：

```text
当前帧 feats_undistort / feats_down_body
        |
        | publish_map()，转换到 camera_init 坐标系
        v
pcl_wait_pub 追加当前帧
        |
        | save_to_pcd()
        v
PCD 文件
```

`publish_map()` 并没有执行 `ikdtree.flatten()`，也没有导出 `ikdtree` 当前的全部有效点，而是将当前帧转换后追加到 `pcl_wait_pub`。

当前配置：

```yaml
publish:
    map_en: true
    dense_publish_en: false
```

所以默认使用降采样后的 `feats_down_body`，其降采样分辨率由：

```yaml
filter_size_surf: 0.5
```

决定。

地图定时器周期为 1 秒：

```cpp
map_pub_timer_ -> map_publish_callback()
```

因此当前保存的 PCD 实际上是“每秒采样一帧的扫描累加”，而不是每一帧扫描，也不是 `ikdtree` 地图。

## 3. 为什么保存结果可能不完整

### 3.1 定时采样导致缺帧

`publish_map()` 每秒调用一次。如果雷达频率为 10 Hz，理论上大约只有十分之一的扫描被加入 `pcl_wait_pub`。机器人速度较高时，相邻采样帧之间可能出现空间间隙。

### 3.2 service 可能漏掉最近一帧

`/map_save` 被调用时，只有在 `pcl_wait_pub` 为空的情况下，才会主动调用一次 `publish_map()`。如果缓存已经非空，则直接写文件，最近一次定时器之后处理的扫描可能没有被保存。

### 3.3 保存的不是局部 `ikdtree`

如果期望得到当前 FAST-LIO2 地图，当前代码并没有保存正确的数据源。`ikdtree` 中的点经过体素降采样、更新和滚动删除，而 `pcl_wait_pub` 中是历史扫描的简单累加，两者内容和点数都不同。

### 3.4 长距离运行会增加内存和发布开销

`pcl_wait_pub` 没有清空，运行时间越长，缓存越大。每次发布还会将整个累计点云转换成 ROS 消息，可能导致 CPU、内存占用上升，进一步造成定时器延迟或数据采样变少。

### 3.5 `pcd_save.interval` 当前没有实际作用

配置中虽然存在：

```yaml
pcd_save:
    interval: -1
```

但原本按扫描累积并分文件保存的代码已被注释，当前 service 保存流程不会使用这个参数。

## 4. 两种地图目标

| 目标 | 应保存的数据 | 是否会遗忘历史区域 | 适用场景 |
| --- | --- | --- | --- |
| 当前局部地图 | `ikdtree` flatten 后的有效点 | 会，窗口外点已被删除 | 实时定位、局部规划 |
| 完整全局地图 | 独立的全局点云或分块地图 | 不会，除非主动清理 | 长距离建图、后处理 |

## 5. 建议的实现方向

### 方案 A：保存当前局部地图

在 service 中直接将 `ikdtree` flatten 到点云后写入 PCD。这样保存结果与当前配准使用的地图一致，但只包含滚动窗口内的区域。

### 方案 B：保存完整全局地图

增加独立于 `ikdtree` 的全局地图缓存，在每次成功完成位姿更新后加入当前扫描，并使用体素滤波或分块文件控制内存。这个全局缓存不能依赖 `ikdtree`，因为 `ikdtree` 会主动删除历史区域。

### 方案 C：全局分块保存

按照固定的空间网格或距离区间保存多个 PCD 文件。机器人进入新区域时关闭旧块、创建新块，最终保存时合并文件。对于长距离移动，这比单个无限增长的 `pcl_wait_pub` 更稳定。

无论采用哪种方案，service 都应在保存前明确处理尚未写入缓存的最新扫描，并避免重复追加同一帧。

## 6. 建议的验证方法

运行时检查参数：

```bash
ros2 param get /laser_mapping publish.map_en
ros2 param get /laser_mapping cube_side_length
ros2 param get /laser_mapping mapping.det_range
```

将以下参数暂时打开：

```yaml
runtime_pos_log_enable: true
```

然后观察运行日志或生成的 FAST-LIO 时间日志中的 `kdtree_delete_counter`。长距离移动时，如果该值出现大于 0 的记录，说明滚动窗口已经发生删除。

还可以比较：

1. `/path` 的运动范围；
2. `/Laser_map` 或保存 PCD 的空间范围；
3. `ikdtree` 的有效点数；
4. `pcl_wait_pub` 的累计点数。

如果 PCD 覆盖了较长历史轨迹但存在明显间隙，通常是 1 秒定时采样造成的；如果 PCD 只覆盖当前位置，则应进一步确认实际运行的安装版本、`publish.map_en` 参数和地图定时器是否正常运行。

## 7. 相关代码位置

- 滚动窗口：`src/flio_mapping/src/laserMapping.cpp:235`
- 删除地图点：`src/flio_mapping/src/laserMapping.cpp:279`
- 丢弃被删除点：`src/flio_mapping/src/laserMapping.cpp:226`
- 累加扫描并发布地图：`src/flio_mapping/src/laserMapping.cpp:581`
- 地图定时器：`src/flio_mapping/src/laserMapping.cpp:1143`
- 保存 service：`src/flio_mapping/src/laserMapping.cpp:1148`
- 当前参数：`src/flio_mapping/config/mid360.yaml`
