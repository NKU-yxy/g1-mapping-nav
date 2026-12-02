#!/bin/bash
# 找到 Python 3.10+ 并转给 g1.py
app="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/g1.py"
export PATH="$PATH:/opt/homebrew/bin:/usr/local/bin"
for py in python3 python3.14 python3.13 python3.12 python3.11 python3.10; do
    if "$py" -c 'import sys; sys.exit(sys.version_info < (3, 10))' >/dev/null 2>&1; then
        "$py" "$app" "$@"; code=$?
        if [ "$code" -ne 0 ] || [ "$1" != preview ]; then read -r -p "按回车关闭窗口 " _; fi
        exit "$code"
    fi
done
echo "没有找到 Python 3.10 或更高版本，请从 https://www.python.org/downloads/ 安装"
read -r -p "按回车关闭窗口 " _
exit 1
