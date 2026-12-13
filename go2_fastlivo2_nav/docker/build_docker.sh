#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo 'Usage: build_docker.sh [--proxy http://HOST:PORT] [--no-cache]'
}

package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
build_args=()
while (($#)); do
    case "$1" in
        --proxy)
            if (($# < 2)) || [[ -z "$2" || "$2" == --* ]]; then
                usage >&2
                exit 2
            fi
            build_args+=(--build-arg "HTTP_PROXY=$2" --build-arg "HTTPS_PROXY=$2"
                         --build-arg "http_proxy=$2" --build-arg "https_proxy=$2")
            shift 2
            ;;
        --no-cache)
            build_args+=(--no-cache)
            shift
            ;;
        --help|-h)
            usage
            exit 0
            ;;
        *)
            usage >&2
            exit 2
            ;;
    esac
done

exec docker build "${build_args[@]}" \
    --file "$package_dir/docker/Dockerfile" \
    --tag "${GO2_FASTLIVO2_IMAGE:-go2-fastlivo2-nav:humble}" "$package_dir"
