#!/usr/bin/env bash
# Initialize present USB devices; leave correctly named, UP interfaces alone.
# Mapping is based on USB VID:PID and the Linux gs_usb channel index
# exposed as net_device dev_id:
#   ad50:60c5, dev_id 0/1 -> can1/can2 (MAIN)
#   ad50:60c6, dev_id 0/1 -> can3/can4 (SLAVE)
#   ad50:60c7, dev_id 0/1 -> can5/can6
# can1..can6 use CAN FD with a 1 Mbit/s nominal bitrate, a 5 Mbit/s data
# bitrate, and 75% nominal/data sample points.
set -euo pipefail

readonly USB_VID=ad50
readonly MAIN_PID=60c5
readonly SLAVE_PID=60c6
readonly EXTRA_PID=60c7
readonly LOCK_FILE=/run/canable-gs-usb.lock
readonly BITRATE=1000000
readonly SAMPLE_POINT=0.75
readonly DBITRATE=5000000
readonly DSAMPLE_POINT=0.75

[[ $EUID == 0 ]] || { echo '[ERROR] Run as root (for example, with sudo).' >&2; exit 1; }

[[ $# == 0 || ( $# == 1 && $1 == 1000000 ) ]] || {
    echo '[ERROR] All six interfaces use CAN FD nominal 1000000 bit/s and data 5000000 bit/s; omit arguments or pass only 1000000.' >&2
    exit 2
}

for tool in ip modprobe flock readlink basename grep; do
    command -v "$tool" >/dev/null || {
        echo "[ERROR] Required command not found: $tool" >&2
        exit 3
    }
done

exec 9>"$LOCK_FILE"
flock -w 30 9 || { echo '[ERROR] Another CAN setup is still running.' >&2; exit 4; }

# Check USB presence first: the CAN interfaces may not exist until new_id
# binds the device to gs_usb. Missing USB IDs require no work or waiting.
declare -A present_pids=()
for usbdev in /sys/bus/usb/devices/*; do
    [[ -r $usbdev/idVendor && -r $usbdev/idProduct ]] || continue
    read -r vid < "$usbdev/idVendor" || continue
    read -r pid < "$usbdev/idProduct" || continue
    [[ ${vid,,} == $USB_VID ]] || continue
    [[ $pid == $MAIN_PID || $pid == $SLAVE_PID || $pid == $EXTRA_PID ]] || continue
    present_pids[$pid]=1
done
[[ ${#present_pids[@]} != 0 ]] || exit 0

modprobe gs_usb
modprobe can_raw

# The three firmware IDs are not necessarily in the kernel driver's static ID
# table. new_id is harmless on an already-bound device and makes this work
# with stock kernels without changing the driver source.
bind_usb_id() {
    local pid=$1 new_id=/sys/bus/usb/drivers/gs_usb/new_id
    [[ -w $new_id ]] || { echo "[ERROR] Cannot access $new_id" >&2; return 1; }
    if ! grep -qiE "^[[:space:]]*$USB_VID[[:space:]]+$pid([[:space:]]|$)" "$new_id"; then
        echo "[BIND] USB $USB_VID:$pid"
        printf '%s %s\n' "$USB_VID" "$pid" > "$new_id"
    fi
}
for pid in "$MAIN_PID" "$SLAVE_PID" "$EXTRA_PID"; do
    [[ -v present_pids[$pid] ]] || continue
    bind_usb_id "$pid"
done

declare -A interfaces=() seen_pids=()
declare -a targets=()

# Find the USB device directory from a network device, without assuming that
# the gs_usb interface is exactly one sysfs level below the USB device.
usb_device_for_netdev() {
    local path=$1
    while [[ $path == /sys/* || $path == /sys ]]; do
        if [[ -r $path/idVendor && -r $path/idProduct ]]; then
            printf '%s\n' "$path"
            return 0
        fi
        [[ $path == /sys ]] && break
        path=${path%/*}
    done
    return 1
}

scan_gs_usb() {
    interfaces=()
    seen_pids=()

    local netdev driver usbdev vid pid raw_port port target
    for netdev in /sys/class/net/*; do
        [[ -e $netdev/device/driver ]] || continue
        driver=$(basename -- "$(readlink -f "$netdev/device/driver")")
        [[ $driver == gs_usb ]] || continue
        usbdev=$(usb_device_for_netdev "$(readlink -f "$netdev/device")") || continue

        read -r vid < "$usbdev/idVendor" || continue
        read -r pid < "$usbdev/idProduct" || continue
        [[ ${vid,,} == $USB_VID ]] || continue
        [[ -v present_pids[$pid] ]] || continue
        [[ -r $netdev/dev_id ]] || continue
        read -r raw_port < "$netdev/dev_id" || continue
        case $raw_port in
            0x*|0X*) port=$((raw_port)) ;;
            ''|*[!0-9]*)
                echo "[ERROR] Invalid Linux gs_usb channel dev_id '$raw_port' on $netdev." >&2
                return 1
                ;;
            *) port=$raw_port ;;
        esac

        case "$pid:$port" in
            "$MAIN_PID:0") target=can1;;
            "$MAIN_PID:1") target=can2;;
            "$SLAVE_PID:0") target=can3;;
            "$SLAVE_PID:1") target=can4;;
            "$EXTRA_PID:0") target=can5;;
            "$EXTRA_PID:1") target=can6;;
            *)
                echo "[ERROR] Unexpected USB $vid:$pid Linux gs_usb dev_id=$port on ${netdev##*/}." >&2
                return 1
                ;;
        esac

        [[ ! -v interfaces[$target] ]] || {
            echo "[ERROR] Duplicate USB mapping for $target: ${interfaces[$target]} and ${netdev##*/}." >&2
            return 1
        }
        interfaces[$target]=${netdev##*/}
        seen_pids[$pid]=1
    done
}

scan_gs_usb
setup_result=0
for pid in "$MAIN_PID" "$SLAVE_PID" "$EXTRA_PID"; do
    [[ -v present_pids[$pid] && ! -v seen_pids[$pid] ]] || continue
    echo "[ERROR] USB $USB_VID:$pid is present but no gs_usb CAN interface was created." >&2
    setup_result=1
done

# IFF_UP (flags bit 0) plus the final name identifies an existing initialized
# interface. Do not down, rename or reconfigure it on another USB add event.
for target in can1 can2 can3 can4 can5 can6; do
    [[ -v interfaces[$target] ]] || continue
    current=${interfaces[$target]}
    if [[ $current == "$target" ]]; then
        read -r flags < "/sys/class/net/$current/flags"
        (( flags & 1 )) && continue
    fi
    targets+=("$target")
done

if [[ ${#targets[@]} == 0 ]]; then
    exit "$setup_result"
fi

# Refuse to overwrite unrelated net devices, including a pre-existing
# temporary name from an interrupted previous run.
for target in "${targets[@]}"; do
    current=${interfaces[$target]}
    temporary="cbgs${target#can}"
    if [[ -e /sys/class/net/$target && $current != "$target" ]]; then
        owner_is_mapped=0
        for mapped in "${interfaces[@]}"; do
            [[ $mapped == "$target" ]] && owner_is_mapped=1
        done
        (( owner_is_mapped )) || {
            echo "[ERROR] $target belongs to an unrelated network device; refusing to rename over it." >&2
            exit 6
        }
    fi
    if [[ -e /sys/class/net/$temporary && ${interfaces[$target]} != "$temporary" ]]; then
        echo "[ERROR] Temporary name $temporary is already in use; refusing to rename." >&2
        exit 6
    fi
done

# Free final names among the pending interfaces first. This also handles
# reordered enumeration; initialized interfaces are not in targets.
for target in "${targets[@]}"; do
    current=${interfaces[$target]}
    temporary="cbgs${target#can}"
    ip link set dev "$current" down
    [[ $current == "$temporary" ]] || {
        ip link set dev "$current" name "$temporary"
    }
done

for target in "${targets[@]}"; do
    temporary="cbgs${target#can}"
    ip link set dev "$temporary" name "$target"
    ip link set dev "$target" type can bitrate "$BITRATE" sample-point "$SAMPLE_POINT" dbitrate "$DBITRATE" dsample-point "$DSAMPLE_POINT" fd on loopback off listen-only off
    ip link set dev "$target" up
    echo "[OK] $target is UP as CAN FD; nominal bitrate=$BITRATE, sample-point=$SAMPLE_POINT; data bitrate=$DBITRATE, sample-point=$DSAMPLE_POINT."
done
exit "$setup_result"
