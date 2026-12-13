#!/usr/bin/env bash
# Install the Realtek RTL8812BU (88x2bu) USB Wi-Fi driver on the Go2 Jetson Orin NX.
# Usage: ./orin_00_install_wifi_8812bu.sh [driver_source_dir]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=common_net.sh
source "$SCRIPT_DIR/common_net.sh"

DRIVER_REPO="https://github.com/morrownr/88x2bu-20210702.git"
DEFAULT_DIR="$HOME/88x2bu-20210702"
KERNEL="$(uname -r)"

case "${1:-}" in
    -h|--help)
        echo "用法: $0 [驱动源码目录]"
        echo "  不带参数时优先使用 $DEFAULT_DIR，不存在则从 $DRIVER_REPO 克隆。"
        exit 0
        ;;
esac

echo "=== [Orin 00] 安装 RTL8812BU (88x2bu) USB 无线网卡驱动 ==="
go2_info "内核: $KERNEL  架构: $(uname -m)"

if [[ "$(uname -m)" != "aarch64" ]]; then
    go2_warn "当前不是 aarch64（Jetson Orin）主机，请确认你是在 Go2 的 Orin 上执行。"
fi

if [[ "$(date +%Y)" -lt 2026 ]]; then
    go2_warn "系统时间是 $(date '+%F %T')，时间错误会导致 make/证书校验异常。"
    go2_warn "请先对时，例如: sudo date -s \"2026-12-14 09:00:00\""
fi

if [[ ! -d "/lib/modules/$KERNEL/build" ]]; then
    go2_die "缺少内核头文件 /lib/modules/$KERNEL/build。JetPack 一般自带，请检查 /usr/src/linux-headers-$KERNEL* 是否存在。"
fi
go2_ok "内核头文件存在: /lib/modules/$KERNEL/build"

if command -v lsusb >/dev/null 2>&1; then
    if lsusb | grep -qi 'ID 0bda:'; then
        go2_ok "检测到 Realtek USB 设备: $(lsusb | grep -i 'ID 0bda:' | head -n 1)"
    else
        go2_warn "lsusb 没看到 Realtek 0bda:* 设备，请确认 8812BU 网卡已插入 Orin 的 USB 口（驱动仍会继续安装）。"
    fi
else
    go2_warn "没有 lsusb 命令，跳过 USB 设备检查。"
fi

DRIVER_DIR="${1:-}"
if [[ -n "$DRIVER_DIR" ]]; then
    [[ -d "$DRIVER_DIR" ]] || go2_die "指定的驱动目录不存在: $DRIVER_DIR"
elif [[ -d "$DEFAULT_DIR" ]]; then
    DRIVER_DIR="$DEFAULT_DIR"
else
    command -v git >/dev/null 2>&1 || go2_die "没有 git，且 $DEFAULT_DIR 不存在。请先在笔记本下载驱动后传到 Orin。"
    go2_info "从 $DRIVER_REPO 克隆驱动源码到 $DEFAULT_DIR ..."
    git clone --depth 1 "$DRIVER_REPO" "$DEFAULT_DIR" \
        || go2_die "克隆失败（Orin 可能还没联网）。请在笔记本下载后用 scp/tar 传到 Orin 的 $DEFAULT_DIR。"
    DRIVER_DIR="$DEFAULT_DIR"
fi
DRIVER_DIR="$(cd -- "$DRIVER_DIR" && pwd)"
[[ -f "$DRIVER_DIR/Makefile" ]] || go2_die "$DRIVER_DIR 里没有 Makefile，不是有效的 88x2bu 驱动源码目录。"
go2_info "驱动源码目录: $DRIVER_DIR"

sudo -v || go2_die "需要 sudo 权限。"

install_with_make() {
    go2_info "使用 make 编译安装（约 5~15 分钟，请耐心等待）..."
    (
        cd -- "$DRIVER_DIR"
        make clean >/dev/null 2>&1 || true
        make -j"$(nproc)"
        sudo make install
    )
    sudo depmod -a
}

installed=0
if command -v dkms >/dev/null 2>&1 && [[ -f "$DRIVER_DIR/install-driver.sh" ]]; then
    go2_info "检测到 dkms，执行 install-driver.sh NoPrompt ..."
    if (cd -- "$DRIVER_DIR" && sudo bash ./install-driver.sh NoPrompt); then
        installed=1
    else
        go2_warn "install-driver.sh 失败，改用 make 方式安装。"
    fi
else
    go2_info "未安装 dkms（或缺少 install-driver.sh），直接用 make 安装。"
fi
if [[ "$installed" -eq 0 ]]; then
    install_with_make
fi
go2_ok "驱动编译安装完成。"

go2_info "写入 /etc/modprobe.d/88x2bu.conf（关闭省电、国家码 CN）..."
sudo tee /etc/modprobe.d/88x2bu.conf >/dev/null <<'EOF'
blacklist rtw88_8822bu
options 88x2bu rtw_power_mgnt=0 rtw_enusbss=0 rtw_switch_usb_mode=0 rtw_country_code=CN rtw_led_ctrl=1
EOF

if [[ -d /etc/NetworkManager ]]; then
    go2_info "关闭 NetworkManager 的 Wi-Fi 省电模式..."
    sudo mkdir -p /etc/NetworkManager/conf.d
    printf '[connection]\nwifi.powersave = 2\n' | sudo tee /etc/NetworkManager/conf.d/99-go2-wifi-powersave-off.conf >/dev/null
    if systemctl is-active --quiet NetworkManager 2>/dev/null; then
        sudo systemctl reload NetworkManager 2>/dev/null || sudo systemctl restart NetworkManager || true
    fi
else
    go2_warn "未检测到 NetworkManager，跳过省电配置。"
fi

go2_info "加载 88x2bu 内核模块..."
sudo modprobe -r 88x2bu 2>/dev/null || true
sudo modprobe 88x2bu || go2_die "modprobe 88x2bu 失败，请查看: sudo dmesg | tail -n 50"
sleep 3

if lsmod | grep -q '^88x2bu'; then
    go2_ok "88x2bu 模块已加载。"
else
    go2_die "88x2bu 模块未出现在 lsmod 中，请查看: sudo dmesg | tail -n 50"
fi

WL_IFACES="$(ip -o link show 2>/dev/null | awk -F': ' '{print $2}' | cut -d@ -f1 | grep -E '^wl' || true)"
if [[ -n "$WL_IFACES" ]]; then
    for iface in $WL_IFACES; do
        go2_ok "检测到无线网卡: $iface"
        if command -v iw >/dev/null 2>&1; then
            sudo iw dev "$iface" set power_save off 2>/dev/null || true
        fi
    done
    echo
    go2_info "下一步：连接 5GHz Wi-Fi（把 SXU 换成实际 SSID，--ask 会提示输入密码）："
    echo "  nmcli -f IN-USE,SSID,CHAN,FREQ,SIGNAL device wifi list --rescan yes"
    echo "  sudo nmcli --ask device wifi connect \"SXU\""
    echo "  sudo nmcli connection modify \"SXU\" 802-11-wireless.band a 802-11-wireless.powersave 2"
    echo "  sudo nmcli connection up \"SXU\""
else
    go2_warn "模块已加载但还没看到 wl* 网卡。请拔插一次 8812BU 网卡后执行: ip -o link show"
fi
