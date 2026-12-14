#!/usr/bin/env bash
# Arm, E-stop, or inspect the Go2 sport bridge from the laptop.
# Usage: ./laptop_02_control.sh <rearm|stop|status> [--net easytier|hotspot|wired]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_net.sh
source "$SCRIPT_DIR/common_net.sh"

usage() {
    cat <<'EOF'
用法: ./laptop_02_control.sh <rearm|stop|status> [--net easytier|hotspot|wired]
  stop    立即急停（/go2_nav/estop = true），运动桥锁死，Go2 停止
  rearm   清除急停并解锁（/go2_nav/estop = false，然后调用 /go2_nav/rearm）
  status  查看运动桥状态和关键话题的发布者数量
EOF
}

ACTION=""
NET="easytier"
while (($#)); do
    case "$1" in
        rearm|stop|estop|status) ACTION="$1"; shift ;;
        --net)
            (($# >= 2)) || go2_die "--net 需要参数: easytier | hotspot | wired"
            NET="$(go2_parse_net_flag "$2")"
            shift 2
            ;;
        --net=*) NET="$(go2_parse_net_flag "${1#--net=}")"; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; go2_die "未知参数: $1" ;;
    esac
done
[[ -n "$ACTION" ]] || { usage >&2; exit 2; }

go2_source_ros_humble
go2_setup_network "$NET" >/dev/null

publish_estop() {
    local value="$1"
    if timeout 10 ros2 topic pub --once -w 1 /go2_nav/estop std_msgs/msg/Bool "{data: $value}" >/dev/null; then
        return 0
    fi
    return 1
}

case "$ACTION" in
    stop|estop)
        echo "=== [笔记本 02] 急停 STOP ==="
        if publish_estop true; then
            go2_ok "已发送急停 /go2_nav/estop = true，运动桥已锁死（需 rearm 才能再动）。"
        else
            go2_err "10 秒内没有发现 /go2_nav/estop 的订阅者，急停可能没送达！"
            go2_err "立即用 Go2 遥控器接管（L2+B 阻尼趴下）！"
            exit 1
        fi
        ;;
    rearm)
        echo "=== [笔记本 02] 解锁 REARM ==="
        go2_info "1/2 清除急停: /go2_nav/estop = false"
        if ! publish_estop false; then
            go2_die "10 秒内没有发现 /go2_nav/estop 的订阅者。Orin 上是否已启动 nav_mock / nav_real？网络模式是否一致（--net $NET）？"
        fi
        sleep 0.3
        go2_info "2/2 调用 /go2_nav/rearm（StopMove -> BalanceStand）"
        out="$(timeout 20 ros2 service call /go2_nav/rearm std_srvs/srv/Trigger "{}" 2>&1)" || {
            echo "$out"
            go2_die "调用 /go2_nav/rearm 超时或失败。"
        }
        echo "$out" | tail -n 2
        if grep -q 'success=True' <<<"$out"; then
            go2_ok "已解锁！现在可以在 RViz2 点击「2D Goal Pose」下发目标点。"
            go2_warn "解锁后不要再推遥控器摇杆；随时准备: ./laptop_02_control.sh stop --net $NET"
        else
            go2_die "解锁失败（见上面的 message）。急停未清除或运动桥/Unitree SDK 异常。"
        fi
        ;;
    status)
        echo "=== [笔记本 02] 状态 STATUS ==="
        go2_print_network
        go2_info "运动桥状态 /go2_nav/bridge_status（最多等 5 秒）:"
        if ! timeout 5 ros2 topic echo --no-daemon --once /go2_nav/bridge_status std_msgs/msg/String; then
            go2_warn "5 秒内没收到 /go2_nav/bridge_status（mapping 模式没有运动桥，属正常）。"
        fi
        go2_info "关键话题发布者数量（直连 DDS，不依赖 ros2 daemon）:"
        for topic in /viz/cloud_registered_rgb /viz/livox_360 /odom /local_costmap/costmap /plan; do
            info_out="$(timeout 10 ros2 topic info --no-daemon --spin-time 2 "$topic" 2>&1 || true)"
            count="$(awk -F': ' '/Publisher count/{print $2}' <<<"$info_out")"
            if [[ -n "$count" ]]; then
                printf '    %-30s 发布者: %s\n' "$topic" "$count"
            elif grep -q "Unknown topic" <<<"$info_out"; then
                printf '    %-30s 发布者: 0\n' "$topic"
            else
                err_line="$(awk 'NF {last=$0} END {print last}' <<<"$info_out")"
                printf '    %-30s 查询失败%s\n' "$topic" "${err_line:+ ($err_line)}"
            fi
        done
        ;;
esac
