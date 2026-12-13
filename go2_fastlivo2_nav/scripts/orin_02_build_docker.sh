#!/usr/bin/env bash
# Build the go2-fastlivo2-nav:humble image on the Orin.
# Usage: ./orin_02_build_docker.sh [--proxy http://HOST:PORT] [--no-cache]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_net.sh
source "$SCRIPT_DIR/common_net.sh"

BUILD_SCRIPT="$GO2_NAV_ROOT/docker/build_docker.sh"

[[ -f "$BUILD_SCRIPT" ]] || go2_die "找不到 $BUILD_SCRIPT"
for arg in "$@"; do
    if [[ "$arg" == "-h" || "$arg" == "--help" ]]; then
        echo "用法: $0 [--proxy http://HOST:PORT] [--no-cache]（参数原样传给 docker/build_docker.sh）"
        exit 0
    fi
done

echo "=== [Orin 02] 构建 Docker 镜像 $GO2_IMAGE ==="

if [[ "$(date +%Y)" -lt 2026 ]]; then
    go2_die "系统时间是 $(date '+%F %T')，apt/git 的证书校验会失败。请先对时: sudo date -s \"2026-12-14 09:00:00\""
fi

go2_resolve_docker
go2_info "Docker 可用（${GO2_DOCKER[*]}），构建大约需要 40~90 分钟，请保持 Orin 供电和网络稳定。"
go2_info "构建参数: ${*:-（无）}"

start_ts="$(date +%s)"
if [[ "${GO2_DOCKER[0]}" == "sudo" ]]; then
    sudo env "GO2_FASTLIVO2_IMAGE=$GO2_IMAGE" bash "$BUILD_SCRIPT" "$@"
else
    GO2_FASTLIVO2_IMAGE="$GO2_IMAGE" bash "$BUILD_SCRIPT" "$@"
fi
elapsed=$(( $(date +%s) - start_ts ))

"${GO2_DOCKER[@]}" image inspect "$GO2_IMAGE" >/dev/null 2>&1 || go2_die "构建结束但找不到镜像 $GO2_IMAGE"
go2_ok "镜像 $GO2_IMAGE 构建完成，用时 $((elapsed / 60)) 分 $((elapsed % 60)) 秒。"
go2_info "下一步: ./orin_03_start_container.sh --net easytier"
