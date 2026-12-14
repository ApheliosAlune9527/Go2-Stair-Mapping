#!/usr/bin/env bash
# Shared helpers for the go2_fastlivo2_nav one-click scripts.
# Source this file; do not execute it directly.

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo "common_net.sh 需要被 source，而不是直接执行。" >&2
    exit 2
fi

GO2_COMMON_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
GO2_NAV_ROOT="${GO2_NAV_ROOT:-$(cd -- "$GO2_COMMON_DIR/.." && pwd)}"
GO2_SCRIPTS_DIR="$GO2_NAV_ROOT/scripts"
GO2_CONTAINER_ROOT="/workspace/go2_fastlivo2_nav"
GO2_CONTAINER_NAME="${GO2_CONTAINER_NAME:-go2_fastlivo2_nav}"
GO2_IMAGE="${GO2_FASTLIVO2_IMAGE:-go2-fastlivo2-nav:humble}"
if [[ -z "${GO2_DATA_ROOT:-}" ]]; then
    if [[ -d /go2_data && -w /go2_data ]]; then
        GO2_DATA_ROOT="/go2_data/go2_demo_data"
    else
        GO2_DATA_ROOT="$HOME/go2_demo_data"
    fi
fi
GO2_MAPS_DIR="$GO2_DATA_ROOT/maps"
GO2_BAGS_DIR="$GO2_DATA_ROOT/bags"
GO2_HOTSPOT_XML="/tmp/go2_cyclonedds_hotspot.xml"
GO2_RVIZ_CONFIG="$GO2_NAV_ROOT/rviz/go2_fastlivo2_nav.rviz"
export GO2_NAV_ROOT GO2_CONTAINER_NAME GO2_IMAGE GO2_DATA_ROOT

if [[ -t 1 ]]; then
    GO2_C_RESET=$'\033[0m'
    GO2_C_INFO=$'\033[1;36m'
    GO2_C_OK=$'\033[1;32m'
    GO2_C_WARN=$'\033[1;33m'
    GO2_C_ERR=$'\033[1;31m'
else
    GO2_C_RESET=""
    GO2_C_INFO=""
    GO2_C_OK=""
    GO2_C_WARN=""
    GO2_C_ERR=""
fi

go2_info() { printf '%s[信息]%s %s\n' "$GO2_C_INFO" "$GO2_C_RESET" "$*"; }
go2_ok() { printf '%s[通过]%s %s\n' "$GO2_C_OK" "$GO2_C_RESET" "$*"; }
go2_warn() { printf '%s[警告]%s %s\n' "$GO2_C_WARN" "$GO2_C_RESET" "$*" >&2; }
go2_err() { printf '%s[错误]%s %s\n' "$GO2_C_ERR" "$GO2_C_RESET" "$*" >&2; }
go2_die() { go2_err "$*"; exit 1; }

go2_validate_net() {
    case "${1:-}" in
        easytier|hotspot|wired) return 0 ;;
        *)
            go2_err "未知网络模式: '${1:-}'，只能是 easytier | hotspot | wired"
            return 2
            ;;
    esac
}

# Prints the first UP wireless interface with an IPv4 address (wl*), or
# GO2_HOTSPOT_IFACE when the operator pinned it explicitly.
go2_detect_wifi_iface() {
    if [[ -n "${GO2_HOTSPOT_IFACE:-}" ]]; then
        printf '%s\n' "$GO2_HOTSPOT_IFACE"
        return 0
    fi
    command -v ip >/dev/null 2>&1 || return 1
    local iface
    iface="$(ip -o -4 addr show up 2>/dev/null | awk '{print $2}' | grep -E '^wl' | head -n 1 || true)"
    [[ -n "$iface" ]] || return 1
    printf '%s\n' "$iface"
}

go2_write_hotspot_xml() {
    local iface="$1"
    local tmp
    tmp="$(mktemp /tmp/go2_cyclonedds_hotspot.XXXXXX)" || return 1
    cat >"$tmp" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="$iface" />
      </Interfaces>
      <AllowMulticast>true</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>64</MaxAutoParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
    chmod 0644 "$tmp" || true
    mv -f "$tmp" "$GO2_HOTSPOT_XML" 2>/dev/null || { rm -f "$tmp"; return 1; }
}

# go2_setup_network [easytier|hotspot|wired]
# Exports RMW_IMPLEMENTATION, ROS_DOMAIN_ID, GO2_NET_MODE, GO2_CYCLONEDDS_XML,
# CYCLONEDDS_URI (host path) and GO2_CONTAINER_CYCLONEDDS_URI (container path).
go2_setup_network() {
    local net="${1:-easytier}"
    go2_validate_net "$net" || return 2

    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
    unset ROS_LOCALHOST_ONLY

    local profile=""
    case "$net" in
        easytier) profile="cyclonedds_easytier.xml" ;;
        wired) profile="cyclonedds_wired.xml" ;;
        hotspot)
            local iface=""
            iface="$(go2_detect_wifi_iface || true)"
            if [[ -n "$iface" ]] && go2_write_hotspot_xml "$iface"; then
                GO2_CYCLONEDDS_XML="$GO2_HOTSPOT_XML"
                GO2_CONTAINER_CYCLONEDDS_URI="file://$GO2_HOTSPOT_XML"
                GO2_HOTSPOT_BOUND_IFACE="$iface"
                export GO2_HOTSPOT_BOUND_IFACE
                go2_info "热点模式：CycloneDDS 绑定无线网卡 $iface（eth10 / tun 不参与发现）"
            else
                go2_warn "热点模式：未找到已连接的 wl* 无线网卡（可设置 GO2_HOTSPOT_IFACE=网卡名），回退到 config/cyclonedds_hotspot.xml"
                profile="cyclonedds_hotspot.xml"
            fi
            ;;
    esac
    if [[ -n "$profile" ]]; then
        GO2_CYCLONEDDS_XML="$GO2_NAV_ROOT/config/$profile"
        GO2_CONTAINER_CYCLONEDDS_URI="file://$GO2_CONTAINER_ROOT/config/$profile"
    fi
    if [[ ! -f "$GO2_CYCLONEDDS_XML" ]]; then
        go2_err "找不到 CycloneDDS 配置文件: $GO2_CYCLONEDDS_XML"
        return 1
    fi

    GO2_NET_MODE="$net"
    CYCLONEDDS_URI="file://$GO2_CYCLONEDDS_XML"
    export GO2_NET_MODE GO2_CYCLONEDDS_XML CYCLONEDDS_URI GO2_CONTAINER_CYCLONEDDS_URI
}

go2_print_network() {
    go2_info "网络模式: $GO2_NET_MODE | ROS_DOMAIN_ID=$ROS_DOMAIN_ID | RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
    go2_info "CYCLONEDDS_URI(本机)=$CYCLONEDDS_URI"
    go2_info "CYCLONEDDS_URI(容器)=$GO2_CONTAINER_CYCLONEDDS_URI"
}

# Sources ROS 2 Humble on the laptop and makes sure rmw_cyclonedds_cpp exists.
go2_source_ros_humble() {
    if [[ ! -f /opt/ros/humble/setup.bash ]]; then
        go2_die "未找到 /opt/ros/humble/setup.bash，请先在笔记本上安装 ROS 2 Humble。"
    fi
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
    if ! ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1 \
        && [[ -f "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash" ]]; then
        # shellcheck disable=SC1091
        source "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash"
    fi
    set -u
    if ! ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1; then
        go2_die "缺少 rmw_cyclonedds_cpp，请执行: sudo apt install -y ros-humble-rmw-cyclonedds-cpp"
    fi
}

# Restarts the ros2 CLI daemon when the DDS environment changed or the daemon
# is unhealthy (for example, stuck in `!rclpy.ok()` after a signal), otherwise
# `ros2 topic ...` may report a stale graph or fail with an XML-RPC fault.
go2_refresh_ros2_daemon() {
    local sig_file="/tmp/go2_ros2_daemon_sig_$(id -u)"
    local sig="${RMW_IMPLEMENTATION:-}|${ROS_DOMAIN_ID:-}|${CYCLONEDDS_URI:-}|${ROS_LOCALHOST_ONLY:-}"
    local need_restart=0
    if [[ ! -f "$sig_file" ]] || [[ "$(cat "$sig_file" 2>/dev/null)" != "$sig" ]]; then
        need_restart=1
    elif ! ros2 daemon status 2>/dev/null | grep -q 'The daemon is running'; then
        need_restart=1
    elif ! timeout 4 ros2 topic list >/dev/null 2>&1; then
        need_restart=1
    fi
    if [[ "$need_restart" -eq 1 ]]; then
        ros2 daemon stop >/dev/null 2>&1 || true
        if ros2 daemon status 2>/dev/null | grep -q 'The daemon is running'; then
            pkill -f "ros2cli\.daemon\.daemonize.*--ros-domain-id ${ROS_DOMAIN_ID:-0}" >/dev/null 2>&1 || true
            sleep 0.3
        fi
        if command -v setsid >/dev/null 2>&1; then
            setsid --wait ros2 daemon start >/dev/null 2>&1 || true
        else
            ros2 daemon start >/dev/null 2>&1 || true
        fi
        printf '%s' "$sig" >"$sig_file" 2>/dev/null || true
        go2_info "已按当前网络配置重启 ros2 daemon，等待 3 秒做 DDS 发现..."
        sleep 3
    fi
}

# Docker command prefix: plain docker when the user may talk to the daemon,
# otherwise sudo docker.
go2_resolve_docker() {
    command -v docker >/dev/null 2>&1 || go2_die "未安装 docker。"
    if docker info >/dev/null 2>&1; then
        GO2_DOCKER=(docker)
    elif sudo -n true >/dev/null 2>&1 || [[ -t 0 ]]; then
        go2_warn "当前用户无权直接访问 docker，改用 sudo docker（可执行 sudo usermod -aG docker \$USER 后重新登录免 sudo）"
        GO2_DOCKER=(sudo docker)
        "${GO2_DOCKER[@]}" info >/dev/null 2>&1 || go2_die "Docker 服务不可用，请执行: sudo systemctl start docker"
    else
        go2_die "Docker 服务不可用，请执行: sudo systemctl start docker"
    fi
}

go2_container_state() {
    "${GO2_DOCKER[@]}" inspect -f '{{.State.Status}}' "$GO2_CONTAINER_NAME" 2>/dev/null || echo "missing"
}

go2_parse_net_flag() {
    # usage: go2_parse_net_flag "$2" -> validates and echoes the value
    local value="${1:-}"
    go2_validate_net "$value" || exit 2
    printf '%s\n' "$value"
}
