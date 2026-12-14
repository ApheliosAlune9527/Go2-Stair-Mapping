#!/usr/bin/env bash
# Record the lightweight RViz2 replay topics into /data/bags/go2_demo_<timestamp>
# and back up the saved colour PCD maps.
# Usage: ./orin_05_record_fallback_bag.sh [--net easytier|hotspot|wired] [--backup-only] [--yes]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_net.sh
source "$SCRIPT_DIR/common_net.sh"

NET="easytier"
BACKUP_ONLY=0
ASSUME_YES=0
while (($#)); do
    case "$1" in
        --net)
            (($# >= 2)) || go2_die "--net 需要参数: easytier | hotspot | wired"
            NET="$(go2_parse_net_flag "$2")"
            shift 2
            ;;
        --net=*) NET="$(go2_parse_net_flag "${1#--net=}")"; shift ;;
        --backup-only) BACKUP_ONLY=1; shift ;;
        --yes|-y) ASSUME_YES=1; shift ;;
        -h|--help)
            echo "用法: $0 [--net easytier|hotspot|wired] [--backup-only] [--yes]"
            echo "  --backup-only  不录包，只把 ~/go2_demo_data/maps 下的 .pcd 备份一份"
            echo "  --yes          备份 PCD 时不询问"
            exit 0
            ;;
        *) go2_die "未知参数: $1（用 --help 查看用法）" ;;
    esac
done

TOPICS=(
    /viz/cloud_registered_rgb
    /viz/livox_360
    /viz/path
    /odom
    /tf
    /tf_static
    /local_costmap/costmap
    /local_costmap/published_footprint
    /plan
    /go2_nav/bridge_status
)
TS="$(date +%Y%m%d_%H%M%S)"
BAG_NAME="go2_demo_$TS"
CONTAINER_BAG="/data/bags/$BAG_NAME"
HOST_BAG="$GO2_BAGS_DIR/$BAG_NAME"

backup_pcd() {
    echo
    go2_info "检查 $GO2_MAPS_DIR 中保存的彩色 PCD 地图..."
    if [[ ! -d "$GO2_MAPS_DIR" ]]; then
        go2_warn "$GO2_MAPS_DIR 不存在，跳过 PCD 备份。"
        return 0
    fi
    local files=()
    mapfile -t files < <(cd -- "$GO2_MAPS_DIR" && find . -path './backup_*' -prune -o -type f -name '*.pcd' -print 2>/dev/null | sort)
    if ((${#files[@]} == 0)); then
        go2_warn "还没有 .pcd 文件。FAST-LIVO2 只在建图进程按 Ctrl+C 正常退出时写 PCD；"
        go2_warn "退出后再执行: ./orin_05_record_fallback_bag.sh --backup-only"
        return 0
    fi
    local f
    for f in "${files[@]}"; do
        echo "    $(du -h "$GO2_MAPS_DIR/$f" | cut -f1)  $GO2_MAPS_DIR/${f#./}"
    done
    local answer="y"
    if [[ "$ASSUME_YES" -eq 0 && -t 0 ]]; then
        read -r -t 30 -p "是否备份以上 PCD 到 $GO2_MAPS_DIR/backup_$TS/ ？[Y/n] " answer || answer="y"
    fi
    case "${answer:-y}" in
        n|N|no|NO) go2_info "已跳过 PCD 备份（原文件保留不动）。"; return 0 ;;
    esac
    local dest="$GO2_MAPS_DIR/backup_$TS"
    mkdir -p "$dest"
    (cd -- "$GO2_MAPS_DIR" && cp -p --parents "${files[@]}" "$dest/")
    go2_ok "PCD 已备份到 $dest（原文件未删除）"
}

if [[ "$BACKUP_ONLY" -eq 1 ]]; then
    echo "=== [Orin 05] 仅备份彩色 PCD 地图 ==="
    backup_pcd
    exit 0
fi

echo "=== [Orin 05] 录制 RViz2 兜底回放数据包 ==="
go2_setup_network "$NET"
go2_print_network
go2_resolve_docker

if [[ "$(go2_container_state)" != "running" ]]; then
    go2_die "容器 $GO2_CONTAINER_NAME 没有运行。先在另一个终端执行 ./orin_04_launch_demo.sh 启动演示。"
fi
if ! pgrep -f 'launch go2_fastlivo2_nav_ros go2_demo_all\.launch\.py' >/dev/null 2>&1; then
    go2_warn "没有检测到正在运行的 go2_demo_all.launch.py，录到的包可能是空的。"
fi
mkdir -p "$GO2_BAGS_DIR"

stop_recorder() {
    # Make sure the recorder inside the container finishes writing metadata.yaml.
    if pgrep -f "[r]os2 bag record .*$CONTAINER_BAG" >/dev/null 2>&1; then
        "${GO2_DOCKER[@]}" exec "$GO2_CONTAINER_NAME" pkill -INT -f "[r]os2 bag record .*$CONTAINER_BAG" >/dev/null 2>&1 \
            || sudo pkill -INT -f "[r]os2 bag record .*$CONTAINER_BAG" >/dev/null 2>&1 || true
        for _ in 1 2 3 4 5 6 7 8 9 10; do
            pgrep -f "[r]os2 bag record .*$CONTAINER_BAG" >/dev/null 2>&1 || break
            sleep 1
        done
    fi
}

FINISHED=0
finish() {
    [[ "$FINISHED" -eq 1 ]] && return 0
    FINISHED=1
    trap - INT TERM
    stop_recorder
    echo
    if [[ -f "$HOST_BAG/metadata.yaml" ]]; then
        go2_ok "数据包已保存: $HOST_BAG ($(du -sh "$HOST_BAG" 2>/dev/null | cut -f1))"
        go2_info "容器内路径: $CONTAINER_BAG"
    elif [[ -d "$HOST_BAG" ]]; then
        go2_warn "数据包目录 $HOST_BAG 存在但缺少 metadata.yaml（录制可能被强制中断）。"
    else
        go2_warn "没有生成数据包目录 $HOST_BAG。"
    fi
    backup_pcd
    echo
    go2_info "传回笔记本（在笔记本上执行）: scp -r unitree@192.168.123.18:$HOST_BAG ~/go2_demo_data/bags/"
}
trap 'go2_info "收到停止信号，正在结束录制..."' INT TERM
trap finish EXIT

EXEC_FLAGS=(-i)
if [[ -t 0 && -t 1 ]]; then
    EXEC_FLAGS=(-it)
fi

go2_info "录制话题: ${TOPICS[*]}"
go2_info "保存到: $HOST_BAG"
go2_info "按 Ctrl+C 结束录制。"
rc=0
"${GO2_DOCKER[@]}" exec "${EXEC_FLAGS[@]}" \
    -e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" \
    -e "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" \
    -e "CYCLONEDDS_URI=$GO2_CONTAINER_CYCLONEDDS_URI" \
    "$GO2_CONTAINER_NAME" \
    go2-nav-entrypoint ros2 bag record -o "$CONTAINER_BAG" "${TOPICS[@]}" || rc=$?
if [[ "$rc" -ne 0 && "$rc" -ne 130 ]]; then
    go2_warn "ros2 bag record 退出码 $rc"
fi
