#!/usr/bin/env bash
# Open the live RViz2 view of the Go2 FAST-LIVO2 + Nav2 demo on the laptop.
# Usage: ./laptop_01_rviz.sh [--net easytier|hotspot|wired]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_net.sh
source "$SCRIPT_DIR/common_net.sh"

NET="easytier"
while (($#)); do
    case "$1" in
        --net)
            (($# >= 2)) || go2_die "--net 需要参数: easytier | hotspot | wired"
            NET="$(go2_parse_net_flag "$2")"
            shift 2
            ;;
        --net=*) NET="$(go2_parse_net_flag "${1#--net=}")"; shift ;;
        -h|--help)
            echo "用法: $0 [--net easytier|hotspot|wired]"
            exit 0
            ;;
        *) go2_die "未知参数: $1（用 --help 查看用法）" ;;
    esac
done

echo "=== [笔记本 01] 启动 RViz2 实时查看 ==="
go2_source_ros_humble
go2_setup_network "$NET"
go2_print_network

[[ -f "$GO2_RVIZ_CONFIG" ]] || go2_die "找不到 RViz2 配置: $GO2_RVIZ_CONFIG"
command -v rviz2 >/dev/null 2>&1 || go2_die "未找到 rviz2，请执行: sudo apt install -y ros-humble-rviz2"

case "$NET" in
    easytier)
        if ! ip -o -4 addr show 2>/dev/null | grep -q 'inet 10\.144\.144\.'; then
            go2_warn "笔记本上没有 10.144.144.x 地址，EasyTier 可能没启动。"
        elif ! ping -c 1 -W 2 10.144.144.3 >/dev/null 2>&1; then
            go2_warn "ping 不通 Orin 的 EasyTier 地址 10.144.144.3。"
        fi
        ;;
    wired)
        if ! ip -o -4 addr show 2>/dev/null | grep -q 'inet 192\.168\.123\.99/'; then
            go2_warn "有线模式要求笔记本 IP 为 192.168.123.99（DDS 单播对端列表里写死了这个地址）。"
        fi
        ;;
    hotspot)
        go2_info "热点模式：笔记本和 Orin 必须连在同一个手机热点上。"
        ;;
esac

rmem="$(sysctl -n net.core.rmem_max 2>/dev/null || echo 0)"
if [[ "$rmem" -lt 16777216 ]]; then
    go2_warn "net.core.rmem_max=$rmem (< 16MB)，大点云可能丢包。可执行:"
    echo "    sudo sysctl -w net.core.rmem_max=16777216 net.core.rmem_default=16777216"
else
    go2_ok "net.core.rmem_max=$rmem"
fi

go2_info "RViz2 配置: $GO2_RVIZ_CONFIG"
if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; then
    go2_ok "检测到 NVIDIA 独显，启用 PRIME offload 渲染。"
    export __NV_PRIME_RENDER_OFFLOAD=1
    export __GLX_VENDOR_LIBRARY_NAME=nvidia
else
    go2_info "未检测到可用的 NVIDIA 独显，使用默认 OpenGL。"
fi

exec rviz2 -d "$GO2_RVIZ_CONFIG"
