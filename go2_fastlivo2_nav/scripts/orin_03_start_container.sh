#!/usr/bin/env bash
# Start (or reuse) the persistent background container go2_fastlivo2_nav.
# Usage: ./orin_03_start_container.sh [--net easytier|hotspot|wired] [--recreate]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_net.sh
source "$SCRIPT_DIR/common_net.sh"

NET="easytier"
RECREATE=0
while (($#)); do
    case "$1" in
        --net)
            (($# >= 2)) || go2_die "--net 需要参数: easytier | hotspot | wired"
            NET="$(go2_parse_net_flag "$2")"
            shift 2
            ;;
        --net=*) NET="$(go2_parse_net_flag "${1#--net=}")"; shift ;;
        --recreate) RECREATE=1; shift ;;
        -h|--help)
            echo "用法: $0 [--net easytier|hotspot|wired] [--recreate]"
            exit 0
            ;;
        *) go2_die "未知参数: $1（用 --help 查看用法）" ;;
    esac
done

echo "=== [Orin 03] 启动常驻容器 $GO2_CONTAINER_NAME ==="
go2_setup_network "$NET"
go2_print_network
go2_resolve_docker

"${GO2_DOCKER[@]}" image inspect "$GO2_IMAGE" >/dev/null 2>&1 \
    || go2_die "镜像 $GO2_IMAGE 不存在，请先运行 ./orin_02_build_docker.sh"

mkdir -p "$GO2_MAPS_DIR" "$GO2_BAGS_DIR"
go2_ok "数据目录: $GO2_MAPS_DIR -> /data/maps，$GO2_BAGS_DIR -> /data/bags"

state="$(go2_container_state)"
if [[ "$RECREATE" -eq 1 && "$state" != "missing" ]]; then
    go2_info "--recreate：删除旧容器 $GO2_CONTAINER_NAME（地图和数据包在宿主机目录，不会丢失）"
    "${GO2_DOCKER[@]}" rm -f "$GO2_CONTAINER_NAME" >/dev/null
    state="missing"
fi

case "$state" in
    running)
        go2_ok "容器已在运行，直接复用（每次 docker exec 都会传入本次的网络配置）。"
        ;;
    missing)
        go2_info "创建新容器..."
        "${GO2_DOCKER[@]}" run -d \
            --name "$GO2_CONTAINER_NAME" \
            --network host \
            --ipc host \
            --privileged \
            -v /dev:/dev \
            -v /dev/bus/usb:/dev/bus/usb \
            -v "$GO2_NAV_ROOT:$GO2_CONTAINER_ROOT" \
            -v "$GO2_MAPS_DIR:/data/maps" \
            -v "$GO2_BAGS_DIR:/data/bags" \
            -v /tmp:/tmp \
            -e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" \
            -e "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" \
            -e "CYCLONEDDS_URI=$GO2_CONTAINER_CYCLONEDDS_URI" \
            -e "GO2_NET_MODE=$GO2_NET_MODE" \
            "$GO2_IMAGE" sleep infinity >/dev/null
        ;;
    *)
        go2_info "容器当前状态为 $state，重新启动..."
        "${GO2_DOCKER[@]}" start "$GO2_CONTAINER_NAME" >/dev/null
        ;;
esac

for _ in 1 2 3 4 5 6 7 8 9 10; do
    [[ "$(go2_container_state)" == "running" ]] && break
    sleep 1
done
if [[ "$(go2_container_state)" != "running" ]]; then
    "${GO2_DOCKER[@]}" logs --tail 30 "$GO2_CONTAINER_NAME" 2>&1 || true
    go2_die "容器 $GO2_CONTAINER_NAME 没有进入 running 状态。"
fi

if ! "${GO2_DOCKER[@]}" exec "$GO2_CONTAINER_NAME" test -f "$GO2_CONTAINER_ROOT/config/MID360s_go2.json"; then
    go2_die "容器内看不到 $GO2_CONTAINER_ROOT/config，挂载异常。可用 --recreate 重建容器。"
fi
go2_ok "容器 $GO2_CONTAINER_NAME 运行中，项目已挂载到 $GO2_CONTAINER_ROOT"
echo
go2_info "下一步（同一个 --net）："
echo "  ./orin_04_launch_demo.sh mapping --net $NET"
echo "  ./orin_04_launch_demo.sh nav_mock --net $NET"
echo "  ./orin_04_launch_demo.sh nav_real --net $NET"
