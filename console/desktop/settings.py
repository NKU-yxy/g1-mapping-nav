"""Per-computer settings: config.ini next to this file, then environment variables."""
import configparser
import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
APP = 'G1现场导航控制台'
DEFAULTS = dict(host='unitree@192.168.123.164', bind_address='', ssh_key='~/.ssh/g1_pc2_console_ed25519')
ENV = dict(host='G1_HOST', bind_address='G1_BIND_ADDRESS', ssh_key='G1_SSH_KEY')


def load(path=None, environ=os.environ):
    parser = configparser.ConfigParser(interpolation=None)
    parser.read(path or ROOT/'config.ini', encoding='utf-8-sig')   # Notepad may add a BOM
    values = dict(DEFAULTS)
    if parser.has_section('robot'):
        values.update({k: v.strip() for k, v in parser['robot'].items() if k in DEFAULTS})
    values.update({k: environ[name] for k, name in ENV.items() if environ.get(name)})
    # These end up on an ssh command line: refuse anything that is not user@host / an address.
    if not re.fullmatch(r'[A-Za-z_][\w.-]*@[A-Za-z0-9][A-Za-z0-9.-]*', values['host']):
        raise ValueError('config.ini 的 host 应写成 用户名@地址，例如 unitree@192.168.123.164')
    if values['bind_address'] and not re.fullmatch(r'[0-9A-Fa-f:.]+', values['bind_address']):
        raise ValueError('config.ini 的 bind_address 应是本机有线网卡的 IP，或留空')
    values['ssh_key'] = str(Path(values['ssh_key']).expanduser())
    return values


def data_dir(platform=sys.platform, environ=os.environ, home=None):
    """Where imported maps are kept. Never inside the git checkout."""
    if environ.get('G1_MAP_LIBRARY'):
        return Path(environ['G1_MAP_LIBRARY'])
    home = home or Path.home()
    if platform == 'win32':
        return Path(environ.get('LOCALAPPDATA') or home/'AppData/Local')/APP
    if platform == 'darwin':
        return home/'Library/Application Support'/APP
    return Path(environ.get('XDG_DATA_HOME') or home/'.local/share')/APP
