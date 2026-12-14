# Go2 机载 FAST-LIVO2 彩色建图 + Nav2 自主导航 (`go2_fastlivo2_nav`)

在 Go2 背部 Jetson Orin NX（Ubuntu 20.04 / JetPack 5 / `5.10.104-tegra`）上用 Docker 运行 ROS 2 Humble：Livox MID-360S + RealSense D435i → FAST-LIVO2 彩色三维建图 → Nav2 局部避障导航 → Unitree SportClient 运动桥。笔记本（Ubuntu 22.04 + ROS 2 Humble）通过 EasyTier / 手机热点 / 网线用 RViz2 实时查看，并在 RViz2 里点击 `2D Goal Pose` 让 Go2 自主走到目标点。

完整的一键复制粘贴逐步指引已拆分为两份手册：
- 首次安装、无线网卡、EasyTier 与构建镜像：**[部署手册_一键复制粘贴.md](部署手册_一键复制粘贴.md)**
- 日常建图、安全演练、参观现场一镜到底演示与应急回放：**[操作手册_一键复制粘贴.md](操作手册_一键复制粘贴.md)**

本 README 是目录与接口速查。

---

## 一、目录结构

| 路径 | 运行位置 | 作用 |
| :--- | :--- | :--- |
| `docker/Dockerfile`、`docker/build_docker.sh`、`docker/entrypoint.sh` | Orin | 构建镜像 `go2-fastlivo2-nav:humble`（FAST-LIVO2、Livox 驱动、RealSense、Nav2、Unitree SDK） |
| `config/` | Orin 容器 / 笔记本 | 雷达、相机、FAST-LIVO2、Nav2、运动桥参数，以及三套 CycloneDDS 网络配置 |
| `ros2_ws/src/go2_fastlivo2_nav_ros/` | Orin 容器 | ROS 2 包：总启动文件 `go2_demo_all.launch.py`、里程计适配、点云降采样、Go2 运动桥 |
| `rviz/go2_fastlivo2_nav.rviz` | 笔记本 | 演示用 RViz2 视图（彩色点云、轨迹、代价地图、规划路径、机身轮廓、TF、`2D Goal Pose`） |
| `scripts/common_net.sh` | 两端 | 公共函数：`go2_setup_network easytier\|hotspot\|wired` 等 |
| `scripts/orin_00_install_wifi_8812bu.sh` | Orin | 安装 RTL8812BU (`88x2bu`) USB 无线网卡驱动，关闭省电 |
| `scripts/orin_01_check_host.sh` | Orin | 宿主机体检；`--stop-host-drivers` 停掉宿主机上抢占传感器的驱动 |
| `scripts/orin_02_build_docker.sh` | Orin | 构建镜像（透传 `--proxy`、`--no-cache`） |
| `scripts/orin_03_start_container.sh` | Orin | 启动常驻容器 `go2_fastlivo2_nav`（`--net`、`--recreate`） |
| `scripts/orin_04_launch_demo.sh` | Orin | 启动演示：`mapping` / `nav_mock`（默认）/ `nav_real` / `nav_only` |
| `scripts/orin_05_record_fallback_bag.sh` | Orin | 录制 RViz2 兜底回放包，并备份彩色 PCD |
| `scripts/laptop_01_rviz.sh` | 笔记本 | 按网络模式打开 RViz2（自动启用 NVIDIA 独显） |
| `scripts/laptop_02_control.sh` | 笔记本 | `rearm` 解锁 / `stop` 急停 / `status` 状态 |
| `scripts/laptop_03_fallback_replay.sh` | 笔记本 | 完全离线回放兜底包到 RViz2 |
| `VERIFICATION.md` | — | 核心包的离线测试与构建验证记录 |

数据目录（Orin 宿主机）：`~/go2_demo_data/maps` 挂载为容器 `/data/maps`（FAST-LIVO2 的 PCD 输出目录），`~/go2_demo_data/bags` 挂载为 `/data/bags`。

---

## 二、固定约定

| 项目 | 值 |
| :--- | :--- |
| ROS 2 | `ROS_DOMAIN_ID=20`，`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` |
| Docker 镜像 / 容器 | `go2-fastlivo2-nav:humble` / `go2_fastlivo2_nav` |
| 容器内项目路径 | `/workspace/go2_fastlivo2_nav` |
| Orin 地址 | `eth10` = `192.168.123.18`，EasyTier = `10.144.144.3` |
| 传感器 / 机器狗 | MID-360S `192.168.123.20`，Go2 运动控制板 `192.168.123.161`，D435i USB `8086:0b3a` |
| 笔记本地址要求 | EasyTier 必须是 `10.144.144.1`、`.2` 或 `.5` 之一；有线模式必须是 `192.168.123.99` |

| 话题 / 服务 | 类型 | 说明 |
| :--- | :--- | :--- |
| `/viz/cloud_registered_rgb` | `sensor_msgs/msg/PointCloud2` | 彩色点云（`camera_init`，Best Effort，10.0 Hz，3 cm 体素，单帧上限 8000 点） |
| `/viz/livox_360` | `sensor_msgs/msg/PointCloud2` | 360° 实时雷达点云（`livox_frame`，Best Effort，原生 10 Hz，4 cm 体素，4500 点上限，盲区过滤 0.45 m） |
| `/viz/path` | `nav_msgs/msg/Path` | Go2 轨迹（`map`，Transient Local） |
| `/odom` | `nav_msgs/msg/Odometry` | `map` → `base_link` |
| `/local_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Nav2 局部代价地图 |
| `/local_costmap/published_footprint` | `geometry_msgs/msg/PolygonStamped` | Go2 机身轮廓 |
| `/plan` | `nav_msgs/msg/Path` | Nav2 规划路径 |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | RViz2 `2D Goal Pose` 目标点 |
| `/go2_nav/estop` | `std_msgs/msg/Bool` | `true` 急停并锁死，`false` 清除急停（清除后仍需 rearm） |
| `/go2_nav/rearm` | `std_srvs/srv/Trigger` | 解锁：`StopMove` → `BalanceStand` |
| `/go2_nav/bridge_status` | `std_msgs/msg/String` | 运动桥 JSON 状态，2 Hz |

---

## 三、演示模式

| `orin_04_launch_demo.sh` 模式 | 对应 launch 参数 | 内容 |
| :--- | :--- | :--- |
| `mapping` | `mode:=mapping` | 传感器 + FAST-LIVO2 建图，无 Nav2、无运动桥 |
| `nav_mock`（默认） | `mode:=all sport_adapter:=mock` | 建图 + Nav2 + 模拟运动桥，腿部电机完全不受控 |
| `nav_real` | `mode:=all sport_adapter:=unitree` | 建图 + Nav2 + 真实运动桥 |
| `nav_only` | `mode:=nav_only sport_adapter:=mock` | 只有 Nav2 + 模拟运动桥 |

附加参数：`--net easytier|hotspot|wired`（默认 `easytier`），`--no-pcd-save`（`enable_pcd_save:=false`），`--` 之后的内容原样追加给 `ros2 launch`。

**运动桥安全设计**：`go2_sport_bridge` 启动时是 **DISARMED（未解锁）**。第一阶段用 Go2 遥控器手动绕场建图时，它不会和遥控器抢控制；准备让 Nav2 自主行走时，才在笔记本执行 `laptop_02_control.sh rearm`（先清除急停，再调用 `/go2_nav/rearm`，Go2 执行 `StopMove` → `BalanceStand`），然后在 RViz2 点击 `2D Goal Pose`。任何时候 `laptop_02_control.sh stop` 都会急停并锁死，必须再次 rearm 才能动。全程必须有人手持 Go2 遥控器。

---

## 四、最短上手流程

以下命令在 Orin 上都先进入脚本目录：

```bash
cd ~/go2_fastlivo2_nav/scripts
```

Orin 首次部署（体检 → 构建镜像 → 启动容器）：

```bash
./orin_01_check_host.sh --stop-host-drivers
```

```bash
./orin_02_build_docker.sh
```

```bash
./orin_03_start_container.sh --net easytier
```

Orin 启动演示（三选一）：

```bash
./orin_04_launch_demo.sh mapping --net easytier
```

```bash
./orin_04_launch_demo.sh nav_mock --net easytier
```

```bash
./orin_04_launch_demo.sh nav_real --net easytier
```

笔记本先进入脚本目录：

```bash
cd ~/go2_fastlivo2_nav/scripts
```

笔记本打开 RViz2：

```bash
./laptop_01_rviz.sh --net easytier
```

笔记本查看状态、解锁、急停：

```bash
./laptop_02_control.sh status --net easytier
```

```bash
./laptop_02_control.sh rearm --net easytier
```

```bash
./laptop_02_control.sh stop --net easytier
```

Orin 另开终端录制兜底包（演示运行期间执行，Ctrl+C 结束）：

```bash
./orin_05_record_fallback_bag.sh --net easytier
```

笔记本离线兜底回放：

```bash
./laptop_03_fallback_replay.sh --loop
```

---

## 五、网络模式说明

| `--net` | CycloneDDS 配置 | 适用场景 |
| :--- | :--- | :--- |
| `easytier` | `config/cyclonedds_easytier.xml`（单播，对端 `10.144.144.1/.2/.3/.5`） | 校园 Wi-Fi 有客户端隔离时的首选 |
| `hotspot` | 自动生成 `/tmp/go2_cyclonedds_hotspot.xml`，只绑定当前已连接的 `wl*` 无线网卡（可用环境变量 `GO2_HOTSPOT_IFACE` 指定）；找不到无线网卡时回退 `config/cyclonedds_hotspot.xml` | 手机 5GHz 热点备胎 |
| `wired` | `config/cyclonedds_wired.xml`（对端 `192.168.123.18`、`192.168.123.99`） | 笔记本网线直连 Go2 调试 |

Orin 上的 `/tmp` 同时挂载进容器，所以热点配置文件在容器内路径不变。Orin 与笔记本必须使用相同的 `--net`。

---

## 六、常见问题

- **RViz2 看不到点云**：两端 `--net` 是否一致；笔记本 EasyTier IP 是否为 `.1/.2/.5`；在笔记本执行 `./laptop_02_control.sh status --net easytier` 看 `/viz/cloud_registered_rgb` 的发布者是否为 1。
- **`orin_01_check_host.sh` 提示系统时间 1970**：在笔记本上用有线网执行下面的命令把笔记本时间同步给 Orin：

```bash
ssh -t unitree@192.168.123.18 "sudo date -s '$(date '+%Y-%m-%d %H:%M:%S')'"
```

- **雷达或相机被占用**：执行 `./orin_01_check_host.sh --stop-host-drivers`。
- **没有保存 PCD**：FAST-LIVO2 只在启动终端按 **一次** Ctrl+C 正常退出时写 PCD，等终端回到提示符后再执行：

```bash
./orin_05_record_fallback_bag.sh --backup-only --yes
```

- **改了 `config/` 里的参数**：项目目录是挂载进容器的，直接重新运行 `orin_04_launch_demo.sh` 即可，无需重建镜像。改了 `ros2_ws/` 里的 Python 代码才需要重新执行 `orin_02_build_docker.sh` 和 `orin_03_start_container.sh --recreate`。
