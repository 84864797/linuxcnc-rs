#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Use LinuxCNC's configuration selector with the private RS desktop profiles.
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
rip=$(realpath -e "${1:?Pass the private USPACE build}")
configs=$(realpath -e "${2:?Pass the RS configuration directory}")

show_message() {
    LINUXCNC_RS_PICKER_MESSAGE="$1" /usr/bin/wish8.6 <<'TCL'
wm withdraw .
tk_messageBox -title LinuxCNC-RS -icon info -message $::env(LINUXCNC_RS_PICKER_MESSAGE)
exit
TCL
}

while :; do
    if ! selected=$(
        LD_LIBRARY_PATH="$rip/lib" /usr/bin/wish8.6 "$rip/tcl/bin/pickconfig.tcl" --rs-config-dir "$configs"
    ); then
        show_message "无法打开配置选择器。请查看 LinuxCNC-RS 启动日志。"
        exit 1
    fi
    [ -n "$selected" ] || exit 0
    selected=$(realpath -e "$selected")
    case "$selected" in
        "$configs"/*/sim.ini)
            profile=$(dirname -- "$selected")
            program="$here/path.ngc"
            if [ -f "$profile/path.ngc" ]; then
                program="$profile/path.ngc"
            fi
            if /usr/bin/python3 "$here/run-axis.py" --config-dir "$profile" "$rip" "$program"; then
                exit 0
            fi
            show_message "配置启动未完成。请检查是否已有 LinuxCNC 窗口正在运行，并查看 LinuxCNC-RS 启动日志。"
            exit 1
            ;;
        "$configs"/*)
            show_message "这套配置已保存在 RS 目录中。当前私有源码构建支持 AXIS-SIM，Mesa 和其他配置需要相应的 RS 运行模块。请选择 AXIS-SIM 启动软件仿真。"
            ;;
        *)
            show_message "请选择 LinuxCNC-RS 配置目录中的 INI 文件。"
            ;;
    esac
done
