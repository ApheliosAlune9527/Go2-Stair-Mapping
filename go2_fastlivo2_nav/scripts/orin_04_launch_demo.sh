#!/usr/bin/env bash
# Launch the FAST-LIVO2 + Nav2 demo inside the go2_fastlivo2_nav container.
# Usage: ./orin_04_launch_demo.sh [mapping|nav_mock|nav_real|nav_only]
#            [--net easytier|hotspot|wired] [--no-pcd-save] [-- extra:=launch_args]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_net.sh
source "$SCRIPT_DIR/common_net.sh"

usage() {
    cat <<'EOF'
用法: ./orin_04_launch_demo.sh [模式] [--net easytier|hotspot|wired] [--no-pcd-save] [-- 额外launch参数]
  mapping   纯建图：雷达 + 相机 + FAST-LIVO2，无 Nav2、无运动桥
  nav_mock  建图 + Nav2 + 模拟运动桥（默认，腿部电机不受控，最安全）
  nav_real  建图 + Nav2 + 真实 Unitree 运动桥（启动时为 DISARMED，需 rearm 才会动）
  nav_only  只启动 Nav2 + 模拟运动桥（不启动传感器和建图）
EOF
}

DEMO_MODE="nav_mock"
NET="easytier"
PCD_SAVE="true"
EXTRA_ARGS=()
while (($#)); do
    case "$1" in
        mapping|nav_mock|nav_real|nav_only) DEMO_MODE="$1"; shift ;;
        --net)
            (($# >= 2)) || go2_die "--net 需要参数: easytier | hotspot | wired"
            NET="$(go2_parse_net_flag "$2")"
            shift 2
            ;;
        --net=*) NET="$(go2_parse_net_flag "${1#--net=}")"; shift ;;
        --no-pcd-save) PCD_SAVE="false"; shift ;;
        --) shift; EXTRA_ARGS=("$@"); break ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; go2_die "未知参数: $1" ;;
    esac
done

case "$DEMO_MODE" in
    mapping) LAUNCH_MODE="mapping"; SPORT_ADAPTER="mock" ;;
    nav_mock) LAUNCH_MODE="all"; SPORT_ADAPTER="mock" ;;
    nav_real) LAUNCH_MODE="all"; SPORT_ADAPTER="unitree" ;;
    nav_only) LAUNCH_MODE="nav_only"; SPORT_ADAPTER="mock" ;;
esac

echo "=== [Orin 04] 启动演示: $DEMO_MODE (mode:=$LAUNCH_MODE sport_adapter:=$SPORT_ADAPTER) ==="
go2_setup_network "$NET"
go2_print_network
go2_resolve_docker

state="$(go2_container_state)"
if [[ "$state" != "running" ]]; then
    go2_warn "容器 $GO2_CONTAINER_NAME 当前状态: $state，自动执行 orin_03_start_container.sh ..."
    bash "$SCRIPT_DIR/orin_03_start_container.sh" --net "$NET"
    go2_setup_network "$NET" >/dev/null
fi

# Container processes are visible from the host PID namespace.
if pgrep -f 'launch go2_fastlivo2_nav_ros go2_demo_all\.launch\.py' >/dev/null 2>&1; then
    go2_die "容器里已经有一个 go2_demo_all.launch.py 在运行。请先在那个终端按 Ctrl+C 停止，再重新启动。"
fi

if [[ "$LAUNCH_MODE" != "nav_only" ]]; then
    if ! ping -c 1 -W 1 192.168.123.20 >/dev/null 2>&1; then
        go2_warn "ping 不通 MID-360S (192.168.123.20)，建图可能没有点云。"
    fi
fi

if [[ "$DEMO_MODE" == "nav_real" ]]; then
    if ! ping -c 1 -W 1 192.168.123.161 >/dev/null 2>&1; then
        go2_warn "ping 不通 Go2 运动控制板 (192.168.123.161)，真实运动桥将无法控制机器狗。"
    fi
    printf '\n%s' "$GO2_C_ERR"
    cat <<'EOF'
################################################################################
#  真实运动模式 nav_real —— 安全须知                                           #
#  1. 运动桥启动时是 DISARMED（未解锁）：不会抢遥控器，可放心用遥控器绕场建图。 #
#  2. 只有准备让 Nav2 自主走时，才在笔记本执行: ./laptop_02_control.sh rearm      #
#  3. 解锁后再在 RViz2 点 "2D Goal Pose"；解锁后不要再推遥控器摇杆。            #
#  4. 全程有人手持 Go2 遥控器！异常立即: ./laptop_02_control.sh stop             #
#     或遥控器接管（L2+B 阻尼趴下）。                                           #
################################################################################
EOF
    printf '%s\n' "$GO2_C_RESET"
    if [[ -t 0 ]]; then
        read -r -p "确认遥控器在手、周围 2 米内无人，按回车继续（Ctrl+C 取消）: " _
    fi
fi

LAUNCH_ARGS=(
    "mode:=$LAUNCH_MODE"
    "sport_adapter:=$SPORT_ADAPTER"
    "config_dir:=$GO2_CONTAINER_ROOT/config"
    "launch_sensors:=true"
    "enable_pcd_save:=$PCD_SAVE"
    "viz_voxel_size:=0.03"
    "viz_max_rate_hz:=10.0"
    "viz_max_points:=8000"
)
if ((${#EXTRA_ARGS[@]})); then
    LAUNCH_ARGS+=("${EXTRA_ARGS[@]}")
fi

EXEC_FLAGS=(-i)
if [[ -t 0 && -t 1 ]]; then
    EXEC_FLAGS=(-it)
fi

go2_info "ros2 launch go2_fastlivo2_nav_ros go2_demo_all.launch.py ${LAUNCH_ARGS[*]}"
if [[ "$PCD_SAVE" == "true" && "$LAUNCH_MODE" != "nav_only" ]]; then
    go2_info "彩色 PCD 会在按 Ctrl+C 退出时写入 $GO2_MAPS_DIR（请只按一次 Ctrl+C 并等待退出完成）。"
fi
if [[ "$LAUNCH_MODE" != "mapping" ]]; then
    go2_info "笔记本: ./laptop_01_rviz.sh --net $NET 看图；./laptop_02_control.sh status --net $NET 看状态。"
fi

exec "${GO2_DOCKER[@]}" exec "${EXEC_FLAGS[@]}" \
    -e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" \
    -e "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" \
    -e "CYCLONEDDS_URI=$GO2_CONTAINER_CYCLONEDDS_URI" \
    -e "GO2_NET_MODE=$GO2_NET_MODE" \
    "$GO2_CONTAINER_NAME" \
    go2-nav-entrypoint ros2 launch go2_fastlivo2_nav_ros go2_demo_all.launch.py "${LAUNCH_ARGS[@]}"
