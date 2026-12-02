import contextlib
import fcntl
import json
import os
import time
from pathlib import Path

class Cancelled(Exception):
    pass

@contextlib.contextmanager
def permit(folder, token):
    with (folder / 'lease.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        data = json.loads((folder / 'lease.json').read_text())
        if data['token'] != token or time.monotonic() >= data['until'] or os.getppid() != data['parent']:
            raise Cancelled('现场控制已停止或连接已过期')
        yield

def update(folder, token, until):
    with (folder / 'lease.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        record = folder / 'lease.json'
        if token and record.exists():
            previous = json.loads(record.read_text())
            if previous['token'] != token or time.monotonic() >= previous['until']:
                raise Cancelled('操作授权已撤销或过期，请重新选点')
        tmp = folder / 'lease.tmp'
        tmp.write_text(json.dumps(dict(token=token, until=until, parent=os.getpid())))
        tmp.replace(folder / 'lease.json')
