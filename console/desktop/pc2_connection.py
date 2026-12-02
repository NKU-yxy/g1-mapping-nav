"""Deploy immutable console/map packages and run commands on the robot's PC2 over SSH."""
import hashlib
import math
import subprocess
import tarfile
import tempfile
import uuid
from pathlib import Path

import payload
import settings

CONFIG = settings.load()
HOST = CONFIG['host']
BASE = '/home/'+HOST.split('@')[0]+'/wk_maps'


def options():
    bind = ['-o','BindAddress='+CONFIG['bind_address']] if CONFIG['bind_address'] else []
    return [*bind,'-i',CONFIG['ssh_key'],
            '-o','BatchMode=yes','-o','IdentitiesOnly=yes','-o','StrictHostKeyChecking=yes',
            '-o','ConnectTimeout=4','-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2']


def command(cmd, *, check=True, timeout=35):
    result=subprocess.run(['ssh','-n','-T',*options(),HOST,cmd],capture_output=True,
                          encoding='utf-8',errors='replace',timeout=timeout)
    if check and result.returncode:
        raise ValueError((result.stderr or result.stdout or 'PC2 命令失败').strip()[-1000:])
    return result


def install(archive, dst, marker):
    probe=command('test -f '+dst+'/'+marker,check=False)
    if probe.returncode==0: return
    if probe.returncode!=1: raise ValueError(probe.stderr.strip() or '无法连接 PC2')
    tmp=dst.rsplit('/',1)[0]+'/.install-'+uuid.uuid4().hex
    command('mkdir -p '+tmp)
    sha=hashlib.sha256(archive.read_bytes()).hexdigest()
    subprocess.run(['scp',*options(),'-q',str(archive),HOST+':'+tmp+'/package.tgz'],
                   check=True,timeout=240)
    command(f"cd {tmp} && echo '{sha}  package.tgz' | sha256sum -c - && tar xmzf package.tgz && test -f {marker} && (mv -T {tmp} {dst} || test -f {dst}/{marker})",timeout=120)


def install_code():
    """Put this checkout's console/pc2 on the robot (once per version); return its directory."""
    code,data=payload.build()
    remote=BASE+'/operator_console/'+code
    with tempfile.TemporaryDirectory() as staging:
        archive=Path(staging)/'pc2.tgz'
        archive.write_bytes(data)
        install(archive,remote,'start.sh')
    return remote


def prepare(library, ident):
    remote=install_code()
    directory=library.directory(ident)
    dst=BASE+'/operator_maps/'+ident
    exists=command('test -f '+dst+'/map.json',check=False)
    if exists.returncode not in (0,1): raise ValueError(exists.stderr.strip() or '无法核对 PC2 地图')
    if exists.returncode:
        with tempfile.TemporaryDirectory() as staging:
            bundle=Path(staging)/'map.tgz'
            with tarfile.open(bundle,'w:gz',compresslevel=3) as tar:
                for p in sorted(directory.iterdir()):
                    if p.is_file(): tar.add(p,arcname='./'+p.name)
            install(bundle,dst,'map.json')
    return remote


def origin_command(remote,ident,coords):
    numbers=[float(v) for v in coords]
    if len(numbers) not in (3,4) or not all(math.isfinite(v) for v in numbers):
        raise ValueError('初始位置和朝向必须是有限数值')
    return command('bash '+remote+'/start.sh origin '+ident+' '+' '.join(map(str,numbers)),timeout=90)
