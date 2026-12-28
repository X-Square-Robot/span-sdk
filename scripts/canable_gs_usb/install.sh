#!/usr/bin/env bash
# Usage: sudo bash install.sh [1000000]
set -euo pipefail
[[ $EUID == 0 ]] || { echo 'Run with sudo.' >&2; exit 1; }
[[ $# == 0 || ( $# == 1 && $1 == 1000000 ) ]] || {
    echo '[ERROR] Bitrate is hard-coded to 1000000 bit/s; omit arguments or pass only 1000000.' >&2
    exit 2
}
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
for tool in ip modprobe flock systemctl install udevadm; do
    command -v "$tool" >/dev/null || {
        echo "[ERROR] Required command not found: $tool" >&2
        exit 3
    }
done
echo '[INSTALL] script, systemd service and udev hotplug rule'
install -m 0755 "$ROOT/canable-gs-usb-up.sh" /usr/local/sbin/canable-gs-usb-up.sh
install -m 0644 "$ROOT/canable-gs-usb.service" /etc/systemd/system/canable-gs-usb.service
install -d -m 0755 /etc/udev/rules.d
install -m 0644 "$ROOT/99-canable-gs-usb.rules" /etc/udev/rules.d/99-canable-gs-usb.rules

# Old USBCAN setups left 80-can.network (Name=can*), which makes networkd re-up
# can1..can4 and the renames fail with EBUSY. PEAK pcan netdevs report driver
# "can" while CANable reports "gs_usb", so add Driver=can to keep it PEAK-only.
networkd_changed=0
for NETWORKD_CAN in /etc/systemd/network/80-can.network /etc/systemd/network/81-canfd.network; do
    if [[ -f $NETWORKD_CAN ]] && ! grep -qE '^[[:space:]]*Driver=' "$NETWORKD_CAN"; then
        echo "[NETWORKD] add Driver=can to $NETWORKD_CAN"
        sed -i -E '/^[[:space:]]*\[Match\]/a Driver=can' "$NETWORKD_CAN"
        networkd_changed=1
    fi
done
if (( networkd_changed )); then
    systemctl is-active --quiet systemd-networkd && networkctl reload || true
fi

systemctl daemon-reload
udevadm control --reload-rules
systemctl enable canable-gs-usb.service
if ! systemctl restart canable-gs-usb.service; then
    journalctl -u canable-gs-usb.service -n 60 --no-pager
    exit 1
fi
# Type=oneshot 正常结束后为 inactive，status 会返回 3，不能让 set -e 判为失败。
systemctl --no-pager --full status canable-gs-usb.service || true
echo '[OK] Installed and enabled for subsequent boots.'
