#!/usr/bin/env bash
# Pre-flight health check of the Go2 Jetson Orin host.
# Usage: ./orin_01_check_host.sh [--stop-host-drivers]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_net.sh
source "$SCRIPT_DIR/common_net.sh"

STOP_HOST_DRIVERS=0
while (($#)); do
    case "$1" in
        --stop-host-drivers) STOP_HOST_DRIVERS=1; shift ;;
        -h|--help)
            echo "用法: $0 [--stop-host-drivers]"
            echo "  --stop-host-drivers  停掉宿主机上占用雷达/相机的 livox_ros_driver2_node、realsense2_camera_node"
            exit 0
            ;;
        *) go2_die "未知参数: $1（用 --help 查看用法）" ;;
    esac
done

FAILS=0
WARNS=0
fail() { go2_err "$*"; FAILS=$((FAILS + 1)); }
warn() { go2_warn "$*"; WARNS=$((WARNS + 1)); }

echo "=== [Orin 01] Go2 Orin 宿主机体检 ==="

echo "--- 1. 系统时间 ---"
year="$(date +%Y)"
if [[ "$year" -ge 2026 ]]; then
    go2_ok "系统时间: $(date '+%F %T')"
else
    fail "系统时间是 $(date '+%F %T')（Orin 掉电后常回到 1970），TLS/apt/docker 都会出错。"
    echo "    在 Orin 上执行（改成当前真实时间）: sudo date -s \"2026-12-14 09:00:00\""
    echo "    或在笔记本上执行: ssh -t unitree@192.168.123.18 \"sudo date -s '\$(date '+%Y-%m-%d %H:%M:%S')'\""
fi

echo "--- 2. 功耗模式 ---"
if command -v nvpmodel >/dev/null 2>&1; then
    pm="$(nvpmodel -q 2>/dev/null | head -n 2 | tr '\n' ' ' || true)"
    if [[ -z "$pm" ]]; then
        pm="$(sudo -n nvpmodel -q 2>/dev/null | head -n 2 | tr '\n' ' ' || true)"
    fi
    if [[ -n "$pm" ]]; then
        go2_ok "nvpmodel: $pm"
        if ! grep -qiE 'MAXN|25W' <<<"$pm"; then
            warn "当前功耗模式低于 25W，建图可能掉帧。可按需切到 25W（模式 3，注意切换会触发 Orin 自动重启）"
        fi
    else
        warn "nvpmodel -q 无输出（可能需要 sudo）"
    fi
else
    warn "未找到 nvpmodel（不是 Jetson？）"
fi

echo "--- 3. Go2 内网 eth10 ---"
if ip -o -4 addr show dev eth10 2>/dev/null | grep -q 'inet 192\.168\.123\.18/'; then
    go2_ok "eth10 = 192.168.123.18"
else
    fail "eth10 没有 192.168.123.18（当前: $(ip -o -4 addr show dev eth10 2>/dev/null | awk '{print $4}' | tr '\n' ' ')）"
fi
if ping -c 1 -W 1 192.168.123.20 >/dev/null 2>&1; then
    go2_ok "MID-360S 雷达 192.168.123.20 可达"
else
    fail "ping 不通 MID-360S 雷达 192.168.123.20（检查雷达供电/网线）"
fi
if ping -c 1 -W 1 192.168.123.161 >/dev/null 2>&1; then
    go2_ok "Go2 运动控制板 192.168.123.161 可达"
else
    fail "ping 不通 Go2 运动控制板 192.168.123.161（nav_real 无法控制腿部）"
fi

echo "--- 4. D435i 相机 ---"
if command -v lsusb >/dev/null 2>&1 && lsusb -d 8086:0b3a >/dev/null 2>&1; then
    speed=""
    for dev in /sys/bus/usb/devices/*; do
        if [[ -f "$dev/idVendor" && -f "$dev/idProduct" ]] \
            && [[ "$(cat "$dev/idVendor")" == "8086" && "$(cat "$dev/idProduct")" == "0b3a" ]]; then
            speed="$(cat "$dev/speed" 2>/dev/null || true)"
            break
        fi
    done
    if [[ -n "$speed" && "$speed" -ge 5000 ]]; then
        go2_ok "D435i (8086:0b3a) 已连接，USB 速率 ${speed} Mbps (USB3)"
    else
        warn "D435i 已连接，但 USB 速率是 ${speed:-未知} Mbps，建议换 USB3 口/线（蓝色口）"
    fi
else
    fail "lsusb 没有找到 D435i (8086:0b3a)"
fi

echo "--- 5. 8812BU 无线网卡 ---"
if lsmod 2>/dev/null | grep -q '^88x2bu'; then
    go2_ok "88x2bu 驱动已加载"
else
    warn "88x2bu 驱动未加载（先运行 orin_00_install_wifi_8812bu.sh）"
fi
wl_list="$(ip -o link show 2>/dev/null | awk -F': ' '{print $2}' | cut -d@ -f1 | grep -E '^wl' || true)"
if [[ -z "$wl_list" ]]; then
    warn "没有 wl* 无线网卡"
else
    for iface in $wl_list; do
        ipv4="$(ip -o -4 addr show dev "$iface" 2>/dev/null | awk '{print $4}' | head -n 1)"
        freq=""
        ssid=""
        if command -v iw >/dev/null 2>&1; then
            freq="$(iw dev "$iface" link 2>/dev/null | awk '/freq:/{print $2}' | cut -d. -f1 || true)"
            ssid="$(iw dev "$iface" link 2>/dev/null | awk -F': ' '/SSID:/{print $2}' || true)"
        fi
        if [[ -z "$ipv4" ]]; then
            warn "$iface 未连接 Wi-Fi"
        elif [[ -n "$freq" && "$freq" -ge 5000 ]]; then
            go2_ok "$iface 已连接 ${ssid:-?} ${freq} MHz (5GHz)，IP $ipv4"
        else
            warn "$iface 已连接 ${ssid:-?}，频率 ${freq:-未知} MHz，IP $ipv4（建议使用 5GHz）"
        fi
    done
fi

echo "--- 6. EasyTier ---"
et_iface="$(ip -o -4 addr show 2>/dev/null | awk '$4 ~ /^10\.144\.144\.3\// {print $2}' | head -n 1)"
if [[ -n "$et_iface" ]]; then
    go2_ok "EasyTier 虚拟网卡 $et_iface = 10.144.144.3"
else
    warn "没有找到 10.144.144.3（EasyTier 未启动？热点/有线模式可忽略）"
fi

echo "--- 7. Docker ---"
if command -v docker >/dev/null 2>&1; then
    if systemctl is-active --quiet docker 2>/dev/null || docker info >/dev/null 2>&1; then
        go2_ok "Docker 服务运行中"
        if docker image inspect "$GO2_IMAGE" >/dev/null 2>&1 \
            || sudo -n docker image inspect "$GO2_IMAGE" >/dev/null 2>&1; then
            go2_ok "镜像 $GO2_IMAGE 已存在"
        else
            warn "镜像 $GO2_IMAGE 不存在（运行 orin_02_build_docker.sh 构建）"
        fi
        state="$(docker inspect -f '{{.State.Status}}' "$GO2_CONTAINER_NAME" 2>/dev/null \
            || sudo -n docker inspect -f '{{.State.Status}}' "$GO2_CONTAINER_NAME" 2>/dev/null || echo "不存在")"
        go2_info "容器 $GO2_CONTAINER_NAME 状态: $state"
    else
        fail "Docker 服务未运行: sudo systemctl start docker"
    fi
else
    fail "未安装 docker"
fi

echo "--- 8. 宿主机传感器驱动冲突 ---"
host_driver_pids() {
    local pid
    for pid in $(pgrep -f 'livox_ros_driver2_node|realsense2_camera_node' 2>/dev/null || true); do
        [[ "$pid" == "$$" ]] && continue
        # Processes inside our container are expected; only host processes conflict.
        if grep -qE 'docker|containerd' "/proc/$pid/cgroup" 2>/dev/null; then
            continue
        fi
        echo "$pid"
    done
}
conflicts="$(host_driver_pids)"
if [[ -z "$conflicts" ]]; then
    go2_ok "宿主机上没有占用雷达/相机的驱动进程"
else
    for pid in $conflicts; do
        go2_warn "宿主机进程占用传感器: PID $pid $(tr '\0' ' ' <"/proc/$pid/cmdline" 2>/dev/null | cut -c1-120)"
    done
    if [[ "$STOP_HOST_DRIVERS" -eq 1 ]]; then
        go2_info "正在停止宿主机传感器驱动（SIGINT，5 秒后 SIGTERM）..."
        for pid in $conflicts; do
            kill -INT "$pid" 2>/dev/null || sudo kill -INT "$pid" 2>/dev/null || true
        done
        for _ in 1 2 3 4 5; do
            sleep 1
            [[ -z "$(host_driver_pids)" ]] && break
        done
        for pid in $(host_driver_pids); do
            kill -TERM "$pid" 2>/dev/null || sudo kill -TERM "$pid" 2>/dev/null || true
        done
        sleep 1
        if [[ -z "$(host_driver_pids)" ]]; then
            go2_ok "宿主机传感器驱动已停止"
        else
            fail "仍有宿主机传感器驱动在运行: $(host_driver_pids | tr '\n' ' ')"
        fi
    else
        fail "请重新运行: $0 --stop-host-drivers"
    fi
fi

echo
echo "=== 体检结果: 失败 $FAILS 项，警告 $WARNS 项 ==="
if [[ "$FAILS" -gt 0 ]]; then
    go2_err "请先处理上面的 [错误] 项再启动演示。"
    exit 1
fi
go2_ok "关键项全部通过。下一步: ./orin_02_build_docker.sh（已有镜像可跳过）或 ./orin_03_start_container.sh"
