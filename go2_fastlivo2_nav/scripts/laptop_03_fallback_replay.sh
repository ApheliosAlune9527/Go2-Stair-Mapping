#!/usr/bin/env bash
# Offline fallback: replay a recorded go2_demo bag into RViz2 on the laptop only.
# Usage: ./laptop_03_fallback_replay.sh [BAG_DIR] [--loop] [--no-rviz]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_net.sh
source "$SCRIPT_DIR/common_net.sh"

BAG_DIR=""
LOOP=0
START_RVIZ=1
while (($#)); do
    case "$1" in
        --loop) LOOP=1; shift ;;
        --no-rviz) START_RVIZ=0; shift ;;
        -h|--help)
            echo "用法: $0 [数据包目录] [--loop] [--no-rviz]"
            echo "  不指定目录时扫描 ~/go2_demo_data/bags 与 $GO2_NAV_ROOT/bags 让你选择"
            exit 0
            ;;
        -*) go2_die "未知参数: $1（用 --help 查看用法）" ;;
        *) BAG_DIR="$1"; shift ;;
    esac
done

echo "=== [笔记本 03] 离线兜底回放（完全不需要网络） ==="
go2_source_ros_humble

# Fully isolated from the live demo graph.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=42
unset CYCLONEDDS_URI
go2_info "隔离环境: ROS_LOCALHOST_ONLY=1, ROS_DOMAIN_ID=42, 未设置 CYCLONEDDS_URI"

if [[ -z "$BAG_DIR" ]]; then
    SEARCH_DIRS=()
    [[ -d "$GO2_BAGS_DIR" ]] && SEARCH_DIRS+=("$GO2_BAGS_DIR")
    [[ -d "$GO2_NAV_ROOT/bags" ]] && SEARCH_DIRS+=("$GO2_NAV_ROOT/bags")
    BAGS=()
    if ((${#SEARCH_DIRS[@]})); then
        mapfile -t BAGS < <(
            find -L "${SEARCH_DIRS[@]}" -maxdepth 2 -name metadata.yaml -printf '%T@ %h\n' 2>/dev/null \
                | sort -rn | cut -d' ' -f2- | awk '!seen[$0]++'
        )
    fi
    if ((${#BAGS[@]} == 0)); then
        go2_die "在 $GO2_BAGS_DIR 和 $GO2_NAV_ROOT/bags 下都没有找到数据包（含 metadata.yaml 的目录）。"
    fi
    echo "可用数据包（从新到旧）:"
    for i in "${!BAGS[@]}"; do
        printf '  [%d] %s (%s)\n' "$((i + 1))" "${BAGS[$i]}" "$(du -sh "${BAGS[$i]}" 2>/dev/null | cut -f1)"
    done
    pick="1"
    if [[ -t 0 ]]; then
        read -r -t 20 -p "输入编号（直接回车或 20 秒后自动播放最新 [1]）: " pick || pick="1"
    fi
    pick="${pick:-1}"
    if ! [[ "$pick" =~ ^[0-9]+$ ]] || ((pick < 1 || pick > ${#BAGS[@]})); then
        go2_die "无效编号: $pick"
    fi
    BAG_DIR="${BAGS[$((pick - 1))]}"
fi
[[ -f "$BAG_DIR/metadata.yaml" ]] || go2_die "$BAG_DIR 不是 ros2 数据包目录（缺少 metadata.yaml）。"
BAG_DIR="$(cd -- "$BAG_DIR" && pwd)"

RVIZ_PIDFILE="/tmp/go2_fallback_rviz_$(id -u).pid"
RVIZ_PID=""
cleanup() {
    trap - INT TERM EXIT
    echo
    if [[ -n "$RVIZ_PID" ]] && kill -0 "$RVIZ_PID" 2>/dev/null; then
        go2_info "关闭本脚本启动的 RViz2 (PID $RVIZ_PID)"
        # Background jobs of a non-interactive shell ignore SIGINT, so use SIGTERM.
        kill -TERM "$RVIZ_PID" 2>/dev/null || true
    fi
    if [[ -n "$RVIZ_PID" ]]; then
        rm -f "$RVIZ_PIDFILE"
    fi
    go2_ok "回放已结束。"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

if [[ "$START_RVIZ" -eq 1 ]]; then
    command -v rviz2 >/dev/null 2>&1 || go2_die "未找到 rviz2，请执行: sudo apt install -y ros-humble-rviz2"
    existing=""
    if [[ -f "$RVIZ_PIDFILE" ]]; then
        existing="$(cat "$RVIZ_PIDFILE" 2>/dev/null || true)"
        if [[ -z "$existing" ]] || ! kill -0 "$existing" 2>/dev/null; then
            existing=""
        fi
    fi
    if [[ -n "$existing" ]]; then
        go2_ok "复用已在运行的回放 RViz2 (PID $existing)"
    else
        rviz_env=()
        if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; then
            rviz_env=(__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia)
        fi
        go2_info "后台启动 RViz2: $GO2_RVIZ_CONFIG"
        env "${rviz_env[@]}" rviz2 -d "$GO2_RVIZ_CONFIG" >/tmp/go2_fallback_rviz.log 2>&1 &
        RVIZ_PID=$!
        echo "$RVIZ_PID" >"$RVIZ_PIDFILE"
        sleep 4
        kill -0 "$RVIZ_PID" 2>/dev/null || go2_die "RViz2 启动失败，日志: /tmp/go2_fallback_rviz.log"
    fi
fi

PLAY_ARGS=("$BAG_DIR" --rate 1.0)
if [[ "$LOOP" -eq 1 ]]; then
    PLAY_ARGS+=(--loop)
fi
go2_info "回放: ros2 bag play ${PLAY_ARGS[*]}"
go2_info "按 Ctrl+C 结束回放。"
ros2 bag play "${PLAY_ARGS[@]}" || true

if [[ -n "$RVIZ_PID" ]] && kill -0 "$RVIZ_PID" 2>/dev/null; then
    go2_info "数据包播放完毕，RViz2 保持打开展示最终地图。关闭 RViz2 窗口或按 Ctrl+C 退出。"
    wait "$RVIZ_PID" 2>/dev/null || true
fi
