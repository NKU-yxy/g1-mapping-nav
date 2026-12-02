"""Fixed operations for the field console over an authenticated PC2 command session."""
import base64
from concurrent.futures import ThreadPoolExecutor
import json
import os
import sys
import threading
from pathlib import Path

def serve(snapshot, plan, console):
    replies = os.fdopen(3,'w',encoding='ascii',buffering=1)
    output_lock = threading.Lock()
    def run(req):
        ident = req.get('id')
        try:
            op = req['op']
            data = req.get('data',{})
            if op == 'state': result = snapshot()
            elif op == 'plan': result = {'points':plan(float(data['x']),float(data['y']))}
            elif op == 'start': result = console.start(data)
            elif op == 'stop': result = console.stop()
            elif op == 'beat': result = console.beat(data)
            elif op in ('rgb','depth'):
                img = Path(op+'.jpg')
                result = base64.b64encode(img.read_bytes()).decode('ascii') if img.is_file() else None
            else: raise ValueError('未知控制台操作')
            response = {'id':ident,'value':result}
        except Exception as exc:
            response = {'id':ident,'error':str(exc)}
        with output_lock:
            replies.write(json.dumps(response,allow_nan=False)+'\n')
    with ThreadPoolExecutor(max_workers=4) as workers:
        for line in sys.stdin.buffer:
            req = json.loads(line)
            # Stop, start and heartbeat retain their wire order. Planning may take longer.
            if req.get('op') in ('state','plan','rgb','depth'): workers.submit(run,req)
            else: run(req)
        if console.worker: console.stop('现场控制窗口已关闭')
