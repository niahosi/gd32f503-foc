#!/usr/bin/env bash

set -euo pipefail

readonly USBIPD="/mnt/c/Program Files/usbipd-win/usbipd.exe"
readonly JLINK_USB_ID="1366:1020"
# 默认启动 GDB Server，Ozone 入口可指定启动程序并复用 USB 附加逻辑。
readonly JLINK_PROGRAM="${JLINK_PROGRAM:-/usr/bin/JLinkGDBServerCLExe}"

if ! lsusb -d "${JLINK_USB_ID}" >/dev/null 2>&1
then
    if [[ ! -x "${USBIPD}" ]]
    then
        printf '找不到 usbipd：%s\n' "${USBIPD}" >&2
        exit 1
    fi

    bus_id="$("${USBIPD}" list | awk -v usb_id="${JLINK_USB_ID}" '$2 == usb_id {print $1; exit}')"
    if [[ -z "${bus_id}" ]]
    then
        printf 'Windows 未检测到 J-Link（USB ID %s）。\n' "${JLINK_USB_ID}" >&2
        exit 1
    fi

    "${USBIPD}" attach --wsl --busid "${bus_id}"

    for _ in {1..30}
    do
        if lsusb -d "${JLINK_USB_ID}" >/dev/null 2>&1
        then
            break
        fi
        sleep 0.1
    done

    if ! lsusb -d "${JLINK_USB_ID}" >/dev/null 2>&1
    then
        printf 'J-Link 已由 usbipd 附加，但 Ubuntu 尚未枚举到设备。\n' >&2
        exit 1
    fi
fi

exec "${JLINK_PROGRAM}" "$@"
