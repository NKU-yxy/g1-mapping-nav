"""G1 控制台入口，Windows / macOS / Linux 通用。

    python g1.py setup      创建 .venv 并安装依赖（第一次用，需要联网）
    python g1.py preview    打开地图控制台（不连机器人也能用）
    python g1.py check      检查 SSH 配置和机器人连接
    python g1.py bridge     打开导航桥（机器人可能行走，保持窗口打开）
    python g1.py stop       取消导航并核对零速
    python g1.py install    只把机载程序装到机器人

只有 preview 需要第三方依赖；stop 仅用标准库，任何时候都能运行。
"""
import importlib.util
import json
import re
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VENV = ROOT/'.venv'
URL = 'http://127.0.0.1:18768'


def venv_python():
    return VENV/('Scripts/python.exe' if sys.platform == 'win32' else 'bin/python')


def setup():
    subprocess.run([sys.executable, '-m', 'venv', str(VENV)], check=True)
    subprocess.run([str(venv_python()), '-m', 'pip', 'install', '-r', str(ROOT/'requirements.txt')], check=True)
    print('依赖已安装。下一步：打开预览')
    return 0


def preview(args):
    if all(importlib.util.find_spec(name) for name in ('numpy', 'PIL', 'yaml')):
        python = sys.executable
    elif venv_python().is_file():
        python = str(venv_python())
    else:
        raise ValueError('缺少依赖。请先运行 00_安装依赖（或 python g1.py setup）')
    return subprocess.run([python, '-u', str(ROOT/'desktop.py'), *args]).returncode


def connection():
    if not shutil.which('ssh') or not shutil.which('scp'):
        raise ValueError('找不到 ssh / scp。Windows 请在「可选功能」里安装 OpenSSH 客户端')
    import pc2_connection as pc2
    if not Path(pc2.CONFIG['ssh_key']).is_file():
        raise ValueError('找不到 SSH 私钥 '+pc2.CONFIG['ssh_key']+'，配置方法见 console/README.md')
    return pc2


def check():
    pc2 = connection()
    print('机器人', pc2.HOST, ' 私钥', pc2.CONFIG['ssh_key'])
    result = pc2.command('if [ -f ~/.g1_nav.env ]; then . ~/.g1_nav.env; fi; '
                         'test -f "${G1_ROOT:-$HOME/g1-mapping-nav}/bridge/run_bridge.sh" && echo ok || echo missing')
    print('SSH 连接正常')
    if result.stdout.strip() != 'ok':
        raise ValueError('机器人上没有找到本仓库。先在 PC2 上安装，或在 ~/.g1_nav.env 里设置 G1_ROOT')
    print('机载仓库已就绪')
    return 0


def current_map():
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(URL+'/state', timeout=4) as response:
            state = json.load(response)
    except OSError as exc:
        raise ValueError('请先打开预览') from exc
    if not state.get('connected'):
        raise ValueError('请先在地图控制台点击「连接机器人预览」')
    ident = state.get('map_id')
    if not isinstance(ident, str) or not re.fullmatch('[a-f0-9]{64}', ident):
        raise ValueError('当前地图编号无效')
    return ident


def remote(mode):
    ident = current_map() if mode == 'bridge' else ''
    pc2 = connection()
    print('正在连接机器人 PC2 ...', flush=True)
    directory = pc2.install_code()
    if mode == 'install':
        print('已安装到 '+directory)
        return 0
    return subprocess.run(['ssh', '-n', '-T', *pc2.options(), pc2.HOST,
                           f'bash {directory}/start.sh {mode} {ident}'.strip()]).returncode


def main(argv):
    mode = argv[0] if argv else ''
    if mode == 'setup': return setup()
    if mode == 'preview': return preview(argv[1:])
    if mode == 'check': return check()
    if mode in ('bridge', 'stop', 'install'): return remote(mode)
    print(__doc__)
    return 0 if mode in ('-h', '--help') else 2


if __name__ == '__main__':
    if sys.version_info < (3, 10):
        sys.exit('需要 Python 3.10 或更高版本，当前是 '+sys.version.split()[0])
    for stream in (sys.stdout, sys.stderr):      # old Windows code pages cannot print every character
        if stream: stream.reconfigure(errors='replace')
    try:
        sys.exit(main(sys.argv[1:]))
    except KeyboardInterrupt:
        sys.exit(130)
    except (ValueError, OSError, subprocess.SubprocessError) as error:
        sys.exit('错误：'+str(error))
