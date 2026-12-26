#!/bin/bash
# HL3606-24 舵机控制界面 macOS 启动器。
# 在 Finder 中双击本文件即可运行；首次运行缺少 pySerial 时，
# 会自动在 gui/.venv 创建虚拟环境并安装。

set -u

GUI_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$GUI_DIR" || exit 1

pause() {
    echo
    read -r -p "按回车键关闭窗口..." _
}

CANDIDATES=()
add_candidate() {
    if [ -n "${1:-}" ] && [ -x "$1" ]; then
        CANDIDATES+=("$1")
    fi
}

add_candidate "$GUI_DIR/.venv/bin/python3"
add_candidate "$(command -v python3 2>/dev/null || true)"
add_candidate "$HOME/.local/bin/python3"
add_candidate "/opt/homebrew/bin/python3"
add_candidate "/usr/local/bin/python3"
add_candidate "/usr/bin/python3"

# 查找可用的 Python；$1 为 1 时要求已经安装 pySerial。
find_python() {
    local need_serial="$1"
    local py
    for py in "${CANDIDATES[@]}"; do
        "$py" -c 'import tkinter' >/dev/null 2>&1 || continue
        if [ "$need_serial" = "1" ]; then
            "$py" -c 'import serial' >/dev/null 2>&1 || continue
        fi
        printf '%s\n' "$py"
        return 0
    done
    return 1
}

if PY="$(find_python 1)"; then
    : # 已有装好 Tkinter 和 pySerial 的 Python。
elif TK_PY="$(find_python 0)"; then
    VENV="$GUI_DIR/.venv"
    if [ ! -x "$VENV/bin/python3" ]; then
        echo "首次运行：正在创建 Python 虚拟环境..."
        if ! "$TK_PY" -m venv "$VENV"; then
            echo
            echo "错误：创建虚拟环境失败（Python: $TK_PY）。"
            pause
            exit 1
        fi
    fi
    PY="$VENV/bin/python3"
    if ! "$PY" -m pip --version >/dev/null 2>&1; then
        "$PY" -m ensurepip --upgrade >/dev/null 2>&1 || true
    fi
    echo "正在安装依赖 pySerial..."
    if ! "$PY" -m pip install --disable-pip-version-check pySerial; then
        echo
        echo "错误：pySerial 安装失败，请检查网络后重新双击本文件。"
        pause
        exit 1
    fi
else
    echo "错误：找不到带有 Tkinter 的 Python 3。"
    echo "请先安装 Python 3（例如执行：brew install python-tk），然后重试。"
    pause
    exit 1
fi

echo "正在启动 HL3606-24 舵机控制界面..."
"$PY" servo_gui.py "$@"
status=$?
if [ "$status" -ne 0 ]; then
    echo
    echo "界面异常退出（退出码 $status）。"
    pause
fi
exit "$status"
