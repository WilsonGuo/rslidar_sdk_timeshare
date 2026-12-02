# rslidar_sdk + timeshare (RoboSense Airy)

基于 RoboSense 官方 `rslidar_sdk`（main，ROS1）+ `rs_driver` v1.5.20，
移植 GUNDA 侧 `HesaiLidar_General_ROS_timeshare` 的 timeshare 机制。

## 机制

每解码完一帧点云，把该帧起始时间戳（UTC 纳秒）写入 `$HOME/timeshare`（16 字节 mmap 文件）：

- offset 0：uint64 纳秒（旧版驱动布局）
- offset 8：同一个纳秒值（`struct time_stamp { int64_t high; int64_t low; }` 消费者读 `low`）
- 两种消费者都能读到有效值

代码：
- `src/utility/timeshare_writer.hpp`（新增）
- `src/source/source_driver.hpp`：`init()` 里 `timeshare_.init()`，`processPointCloud()` 里 `timeshare_.write(msg->timestamp)`

## 编译 / 运行

```bash
source /opt/ros/noetic/setup.bash
cd ~/airy_ws && catkin_make -j$(nproc)
source devel/setup.bash
roslaunch rslidar_sdk airy.launch     # 使用 config/airy.yaml
```

`config/airy.yaml`：`lidar_type: RSAIRY`、MSOP 6699 / DIFOP 7788、
`use_lidar_clock: true`、`ts_first_point: true`。

## 验证

```bash
od -An -tu8 ~/timeshare            # 两个数字应相同，单位 ns
python3 - <<'PY'
import mmap, os, struct, datetime
with open(os.path.expanduser("~/timeshare"), "rb") as f:
    mm = mmap.mmap(f.fileno(), 16, access=mmap.ACCESS_READ)
    a, b = struct.unpack("<QQ", mm[:16])
print(a, b, a == b, datetime.datetime.utcfromtimestamp(a/1e9))
PY
rostopic hz /rslidar_points        # 应为 ~10 Hz
```

## 注意

1. **RSView 与驱动抢端口**：RSView 会绑定 `192.168.1.102:6699/7788`，导致驱动收不到
   MSOP/DIFOP（日志 `ERRCODE_MSOPTIMEOUT`）。两者不能同时运行，跑驱动前先关 RSView。
2. **timeshare 写的是雷达时钟**：只有雷达 GPS/PTP 已同步且 `use_lidar_clock: true` 时才是
   真正的 UTC。当前实验室的 Airy 虽 `sync_sts=Locked`，但 GPRMC 来自同步器的默认时间
   （2025-01-01 12:xx），所以 timeshare 数值并不是真实 UTC；需要给同步器 `$SETTIME`
   或接入 RTK 后才会正确。
3. 若只需 timeshare（不发布点云），可把 `send_point_cloud_ros` 设为 `false`，
   timeshare 仍会在 `processPointCloud()` 中更新。

## ROS2 (Humble) 说明

同一份源码同时支持 ROS1/ROS2（CMake 检测到 `rclcpp` 即编译 ROS2 分支）。
timeshare 实现在公共层 `src/source/source_driver.hpp`，因此 ROS2 下同样生效。

依赖：ROS2 Humble、`rslidar_msg` 包、`libpcap-dev`（或 `-DDISABLE_PCAP_PARSE=ON`）。

```bash
mkdir -p ~/airy_ros2_ws/src && cd ~/airy_ros2_ws/src
git clone --recurse-submodules -b main git@github.com:WilsonGuo/rslidar_sdk_timeshare.git rslidar_sdk
git clone --depth 1 https://github.com/RoboSense-LiDAR/rslidar_msg.git
cd ~/airy_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select rslidar_msg rslidar_sdk
source install/setup.bash
ros2 launch rslidar_sdk airy.launch.py
```

`launch/airy.launch.py` 会把 `config_path` 参数指向已安装的 `config/airy.yaml`；
点云话题 `/rslidar_points`（`sensor_msgs/msg/PointCloud2`），`~/timeshare` 写入逻辑不变。
