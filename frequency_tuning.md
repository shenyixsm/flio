# flio_mapping 雷达发布频率总结

## 结论

当前 MID360 使用 `CustomMsg` 输入。将 Livox ROS 的点云发布频率从 **10 Hz 提高到 20 Hz 后，重复转动 yaw 时的点云漂移现象消失**。这说明在当前机器人运动状态和计算机负载下，20 Hz 更适合当前 FAST-LIO 前端。

这里提高的是 **ROS 点云消息的发布/分包频率**，不是 MID360 的物理扫描频率，也不会增加雷达实际采样点总量或 IMU 采样频率。

## 当前配置

Livox ROS2 驱动：

```python
# livox_ros/src/livox_ros_driver2/launch_ROS2/msg_MID360_launch.py
publish_freq = 20.0
```

FAST-LIO：

```yaml
preprocess:
    lidar_type: 1
    scan_line: 4
    blind: 0.5
    timestamp_unit: 3
    scan_rate: 10
```

`scan_rate` **不需要改成 20**。当前 `lidar_type: 1` 会订阅 Livox `CustomMsg`，每个点已经包含 `offset_time`。FAST-LIO 使用点自身的时间偏移进行运动去畸变，当前路径不依靠 `scan_rate` 推算点时间。

在这份代码中，`scan_rate` 主要用于没有点级时间戳时，根据点云水平角变化估计时间，例如 Velodyne 或某些 `PointCloud2` 输入。因此它表示用于时间估计的扫描速率，不等同于 ROS 点云消息发布频率。

## 为什么 20 Hz 可能减少漂移

从 10 Hz 提高到 20 Hz 后，驱动大致以更短的时间窗口组织点云消息：

```text
10 Hz：约每 100 ms 发布一批点
20 Hz：约每  50 ms 发布一批点
```

在机器人行走、机身上下波动或快速转 yaw 时，20 Hz 具有以下效果：

1. 单帧点云内的机器人运动量更小；
2. FAST-LIO 获得更低的输入延迟；
3. 相邻帧重叠更及时，scan-to-map 匹配更容易保持稳定；
4. 单次回调处理的点云批次通常更小，实时性更好。

因此，当前“20 Hz 后不再漂移”是合理现象，但它并不表示原来的外参或时间同步一定正确。更准确地说，10 Hz 下的单帧运动、处理延迟或计算负载可能已经超过了当前系统的稳定工作范围，20 Hz 改善了前端实时性。

## 20 Hz 能解决什么，不能解决什么

| 问题 | 提高到 20 Hz 的作用 |
| --- | --- |
| 快速转 yaw 时单帧运动过大 | 通常有帮助 |
| 人形机器人行走造成的短时匹配不稳定 | 可能有帮助 |
| 点云处理延迟较大 | 可能降低单帧延迟，但会增加回调次数 |
| LiDAR-IMU 固定时间偏差 | 不能根治 |
| LiDAR-IMU 外参错误或重复变换 | 不能根治 |
| IMU 噪声、振动、Z 轴波动 | 不能根治 |
| FAST-LIO 没有全局回环导致的长期漂移 | 不能解决 |
| `/map_save` 只按约 1 Hz 累加点云 | 不会自动改变 |

特别要注意：提高输入频率不会自动提高当前地图保存频率。若保存逻辑仍由 1 秒定时器触发，保存结果仍可能是“每秒采样一次”的点云累加。

## 推荐配置

当前建议先使用：

```python
publish_freq = 20.0
```

```yaml
preprocess:
    lidar_type: 1
    timestamp_unit: 3
    scan_rate: 10
```

不要为了匹配 `publish_freq: 20.0` 而把 `scan_rate` 改成 20。除非后续改成了没有点级时间戳的 `PointCloud2` 输入，否则该修改对当前 `CustomMsg` 路径没有实际意义。

## 验证方法

启动 Livox 驱动和 `flio_mapping` 后检查实际频率：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic hz /Odometry
```

同时观察：

- FAST-LIO 是否出现消息处理延迟或队列堆积；
- CPU 使用率和内存是否持续上升；
- `/Odometry` 是否连续、没有明显时间跳变；
- 快速转 yaw 后静态墙面、地面是否仍出现双层或扭曲；
- 20 Hz 下保存的地图是否只是更密集，还是仍存在保存缺帧。

当前 Livox 订阅队列深度为 20。若处理速度低于 20 帧/秒，队列可能逐渐积压，此时提高频率反而会增加延迟。应以“无积压、CPU 可承受、点云不漂移”为准，而不是盲目继续提高到 50 Hz。

## 与漂移问题的关系

由于 20 Hz 已明显改善当前 yaw 漂移，后续仍建议保留以下检查：

1. 确认 `/livox/lidar` 和 `/livox/imu` 使用 MID360 设备时间戳；
2. 检查 `MID360_config.json` 中的安装姿态与 FAST-LIO `extrinsic_R/T` 是否存在重复或错误坐标变换；
3. 检查 IMU 是否牢固安装、是否受到人形机器人腿部或机身高频振动影响；
4. 在不同频率下对比 CPU、回调延迟和静态场景点云重合度。

目前可以把 **20 Hz 作为当前系统的推荐运行频率**，但它属于实时性和运动适应性的优化，不是对 FAST-LIO 全局漂移或地图永久保存机制的替代。

## 相关代码位置

- Livox 发布频率：`livox_ros/src/livox_ros_driver2/launch_ROS2/msg_MID360_launch.py`
- Livox 点云分包周期：`livox_ros/src/livox_ros_driver2/src/comm/pub_handler.cpp`
- FAST-LIO 参数读取：`flio_mapping/src/flio_mapping/src/laserMapping.cpp`
- Livox `CustomMsg` 点时间处理：`flio_mapping/src/flio_mapping/src/preprocess.cpp` 的 `avia_handler()`
- 无点级时间戳时的 `scan_rate` 时间估计：`preprocess.cpp` 的 `velodyne_handler()` 和 `mid360_handler()`
