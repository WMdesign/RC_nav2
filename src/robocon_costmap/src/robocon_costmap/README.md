# Robocon_Costmap · R07 软膨胀与内切禁止区

WSL Ubuntu 22.04、ROS 2 Humble，新增依赖 libyaml-cpp-dev。默认回放 ROBOCON2027 的仿真高程，使用 dog27 black / blackW 共用的躯干投影。内切半径 0.070 m，未标定实车。

[完整构建、复验与结果](docs/R07验收报告.md) · [算法学习](docs/R07学习笔记.md) · [七层与性能证据](../../evidence/r07/)

在已构建工作区执行 `ROS_DOMAIN_ID=181 ~/learn/Robocon_Costmap/run.sh view:=inflation`。域号须空闲。先取消 R07 Display 再切换单个调试项。参数文件为 config/inflation.yaml 与 config/field_r07.yaml。保持原默认视图和 view:=cost 入口。

# Robocon_Costmap · R06 全局地形软代价

在 WSL Ubuntu 22.04、ROS 2 Humble 中，将高程 GridMap 转为含八个业务层的连续可通行性地图。高分表示局部几何更容易通过，NaN 表示未知。零分有效。该基线未经实车标定。

## 一键查看代价图

WSL Ubuntu 的现有工作区已编译。下列命令在干净环境中实测通过。域 176 用于这次 R06 验收，同一域只启动一套。若代价窗口已打开，直接执行检查命令即可。原入口不带参数时仍显示评分，默认域为 57。

```bash
ROS_DOMAIN_ID=176 ~/learn/Robocon_Costmap/run.sh view:=cost
```

在 RViz 的 Displays 中，先取消 Terrain Cost，再启用 Traversability 即可查看评分。切回时先关评分。cost 视图用俯视平面，Map 的 costmap 配色中黑色对应 0，灰绿色对应未知。map、flat 视图也提供默认关闭的 Terrain Cost 项。

| 话题 | 类型 | 参数 | 数据 |
|---|---|---|---|
| /robocon/elevation_map | grid_map_msgs/msg/GridMap | input_topic | 高程输入 |
| /robocon/traversability_map | grid_map_msgs/msg/GridMap | output_topic | 原图层与八层计算结果 |
| /robocon/global_costmap_raw | grid_map_msgs/msg/GridMap | raw_topic | terrain_cost，0–252，255 未知 |
| /robocon/global_costmap | nav_msgs/msg/OccupancyGrid | cost_topic | 显示值 0–99，−1 未知 |

原始图读取时必须显式排除 255。显示图有量化损失，不表示占据概率，不可直接用作 Nav2 静态层。三路输出均为 Reliable、Transient Local、Keep Last 1。拒帧时不更新历史缓存，务必核对时间戳。

另开 WSL 终端检查运行中的实例。其他域请同步替换域号。

```bash
cd ~/learn/Robocon_Costmap
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=176 FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/robocon_costmap/config/local.xml"
ros2 topic list -t --no-daemon --spin-time 2
ros2 topic info /robocon/global_costmap --verbose --no-daemon --spin-time 1
```

独立复验使用空闲域。脚本自行启动 run.sh，晚订阅四个话题，再串行发 30 帧。保留 evidence/final/cells.csv 作为 R05 基线。绘图使用 WSL 可读的微软雅黑或 Noto Sans CJK SC。

```bash
ROS_DOMAIN_ID=177 python3 src/robocon_costmap/scripts/verify_r06.py evidence/recheck_r06
```

[中文验收报告](docs/R06验收报告.md) · [单格和坐标学习笔记](docs/R06学习笔记.md) · [R06 证据](../../evidence/r06/)

## 其他启动方式

工程已在 `/home/yoda/learn/Robocon_Costmap` 编译。进入 WSL 后运行下面任意一条，Ctrl+C 结束当前实例再启动下一条。

```bash
~/learn/Robocon_Costmap/run.sh
~/learn/Robocon_Costmap/run.sh view:=flat
~/learn/Robocon_Costmap/run.sh mode:=demo input_layer:=elevation
~/learn/Robocon_Costmap/run.sh mode:=external qos:=sensor input_topic:=/test/in output_topic:=/test/out rviz:=false
```

默认 real 使用随包 ROBOCON2027 场地模型高程，demo 为独立合成坡、台阶、空洞和起伏面。external 只启动计算端及可选 RViz，等待外部数据。run.sh 只在子进程加载 Humble 和本工程，Fast DDS 使用本机共享内存，域号取当前 ROS_DOMAIN_ID，未设时用 57。要在另一终端观察或输入，使用下节同一组环境变量。跨机或已有传感器网络应直接使用 ros2 launch，并与上游统一域号、RMW 和传输配置，取消本机专用 XML。

## 重新构建与测试

从归档解压后先在包含 src 和 run.sh 的目录操作。Zip 在部分系统解压后可能需要恢复脚本执行权限。以下命令在 WSL 中执行。

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/local/bin:/usr/bin:/bin LANG=C.UTF-8 DISPLAY=:0 XDG_RUNTIME_DIR="/run/user/$(id -u)" bash --noprofile --norc
cd ~/learn/Robocon_Costmap
source /opt/ros/humble/setup.bash
chmod +x run.sh src/robocon_costmap/scripts/static_map.py
export ROS_DOMAIN_ID=177 ROS_LOG_DIR="$PWD/log/ros"
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/robocon_costmap/config/local.xml"
export MAKEFLAGS=-j3
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
colcon test --return-code-on-test-failure --event-handlers console_direct+
colcon test-result --verbose
source install/local_setup.bash
ros2 launch robocon_costmap map.launch.py
```

构建需要 ament_cmake、C++17、Eigen3、rclcpp、grid_map_core、grid_map_ros、grid_map_msgs、nav_msgs。启动和验证使用 launch_ros、ament_index_python、rclpy、std_msgs、NumPy、PyYAML、Matplotlib、rviz2、grid_map_rviz_plugin。测试用 ament_cmake_gtest 和 ament_cmake_test。包清单见 package.xml。测试会故意送入缺层及几何错误帧，控制台出现 rejected frame 后应恢复。

## 接口和参数

默认输入 `/robocon/elevation_map`，评分输出 `/robocon/traversability_map`，均为 grid_map_msgs/msg/GridMap。静态输入与输出采用 Reliable、Transient Local、Keep Last 1。外部模式传入 qos:=sensor 将输入改成 Best Effort 和 Volatile。输出仍保留最后一张有效图。错误帧会被拒绝，不能把上一个时间戳的缓存当成新结果。

```bash
ros2 launch robocon_costmap map.launch.py mode:=external input_layer:=elevation input_topic:=/test/in output_topic:=/test/out qos:=sensor rviz:=false
ros2 launch robocon_costmap map.launch.py mode:=demo input_layer:=elevation rviz:=false
```

从 config/baseline.yaml 另存实验配置，保留基线。权重、半分点均按高差、坡度、粗糙度排列，填写三个浮点值。参数在启动时读取，改动后重新启动。示例只在单独副本里使用高差权重。

```bash
experiment=$(mktemp --suffix=.yaml)
sed 's/weights: .*/weights: [1.0, 0.0, 0.0]/' src/robocon_costmap/config/baseline.yaml > "$experiment"
ros2 launch robocon_costmap map.launch.py params:="$experiment" rviz:=false
```

外部图须使用连续列主序 GridMap，原点姿态为单位旋转，中心 z 为零。按 input_layer 精确查找，缺失时打印已有层。八个保留名、重复层、错误布局或不支持的姿态会拒帧。只使用所选层的有限值。输入的其他层逐个保留，输出 basic_layers 为 terrain_elevation。半径必须覆盖至少一个栅格间距。

## RViz 读图

在 Displays 展开 Traversability。Height Transformer 选 GridMapLayer，Height Layer 选 terrain_elevation，即可按实际高程显示。选 Flat 可平铺。Color Transformer 用 IntensityLayer，Color Layer 可从下表选择。默认 map 视图青绿表示高分、红色表示低分。flat 预设显示坡度，红色表示坡度大。暗色空洞及黑边处需结合逐格数据判断，导出图用洋红标记未知。

| Color Layer | 物理意义 | 建议色标 |
|---|---|---|
| terrain_elevation | 所选源高程，m | 场地图 0–0.36 |
| step_height | 四邻补偿突变，m | 0–0.26 |
| slope_deg | 局部坡角，度 | 0–90 |
| roughness | 正交 RMS，m | 0–0.08 |
| traversability_step | 高差分 | 0–1 |
| traversability_slope | 坡度分 | 0–1 |
| traversability_roughness | 粗糙度分 | 0–1 |
| traversability | 加权综合分 | 0–1 |

改层后同步设置 Min/Max Intensity。观察其他场地的物理量可勾选自动范围，比较评分时固定 0–1。静态图若未刷新可取消并重勾显示项触发晚订阅。外部图须把 Fixed Frame 改成来图坐标系，或提供有效 TF。单独运行时没有 TF 树，Global Status 可能有警告，以同帧 GridMap 项状态、地图和时间戳联合核对。

## 排错与复验

在同一环境的另一个终端检查话题和 QoS。若收不到图，先核对两端是否都使用 config/local.xml，再看域号、类型、层名以及输入的持久性。run.sh 仅用于 WSL 本机。不要向已接入车辆的网络重放验证数据。

```bash
ros2 pkg prefix robocon_costmap
ros2 topic info /robocon/traversability_map --verbose --no-daemon --spin-time 3
(cd src/robocon_costmap && sha256sum -c docs/input.sha256)
```

停止当前实例后在空闲本地域复验。脚本会自行启动 real，晚订阅两端并重发 30 帧，写入指定目录。

```bash
python3 src/robocon_costmap/scripts/verify.py evidence/recheck | tee evidence/recheck.txt
```

[算法学习与手算](docs/算法学习.md) · [R00–R05 验收报告](docs/验收报告.md) · [证据目录](../../evidence/final/)
