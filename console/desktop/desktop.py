"""Loopback-only G1 operator UI. PC2 operations use the installed SSH command key."""
import base64
import concurrent.futures as futures
import tempfile
from map_library import MapLibrary, upload_parts
import payload
import pc2_connection as pc2
import settings
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import itertools
import json
import subprocess
import sys
import threading
import time
import urllib.parse
import urllib.request
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PAGES = {'/':'index.html','/cloud3d.js':'cloud3d.js'}      # shared with the robot, from console/pc2
URL = 'http://127.0.0.1:18768'
ASSETS = {**PAGES,'/map.png':'map.png','/map3d.bin':'map3d.bin'}
POST = {'/goal':'plan','/start':'start','/stop':'stop','/beat':'beat'}

class Session:
    def __init__(self, remote, ident, log):
        self.remote, self.ident = remote, ident
        self.p = subprocess.Popen(['ssh','-T',*pc2.options(),pc2.HOST,'bash '+remote+'/start.sh preview '+ident],
                                  stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log)
        self.seq = itertools.count(1)
        self.lock = threading.Lock()
        self.pending = {}
        self.closed = False
        threading.Thread(target=self.read,daemon=True).start()

    def read(self):
        try:
            for line in self.p.stdout:
                reply=json.loads(line)
                with self.lock: job=self.pending.pop(reply['id'],None)
                if job is not None:
                    if 'error' in reply: job.set_exception(ValueError(reply['error']))
                    else: job.set_result(reply['value'])
        finally:
            with self.lock:
                self.closed=True
                for job in self.pending.values(): job.set_exception(ConnectionError('机载控制台连接已中断'))
                self.pending.clear()

    def call(self,op,data=None,timeout=4):
        ident=next(self.seq)
        job=futures.Future()
        with self.lock:
            if self.closed: raise ConnectionError('机载控制台未连接')
            self.pending[ident]=job
            try:
                self.p.stdin.write((json.dumps(dict(id=ident,op=op,data=data or {}))+'\n').encode('ascii'))
                self.p.stdin.flush()
            except BaseException:
                self.pending.pop(ident,None)
                raise
        try: return job.result(timeout=timeout)
        finally:
            with self.lock: self.pending.pop(ident,None)


    def close(self):
        self.p.stdin.close()
        try: self.p.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.p.terminate()
            self.p.wait(timeout=4)

class ConsoleMaps:
    def __init__(self, library):
        self.library = library
        self.ident = library.active()
        self.meta = library.metadata(self.ident)
        self.session = None
        self.switch_lock = threading.Lock()
        self.import_lock = threading.Lock()
        self.error = ''

    def check_id(self, value):
        if value != self.ident: raise ValueError('地图已切换，请刷新页面')

    def live(self):
        if not self.session or self.session.closed:
            raise ValueError('当前地图尚未连接机器人')
        return self.session

    @staticmethod
    def check_state(session):
        s=session.call('state')
        if s.get('map_id')!=session.ident:
            raise ValueError('机载定位地图与当前选图不一致')
        return s

    def state(self):
        ident, meta, session = self.ident, self.meta, self.session
        error=self.error
        if session and not session.closed:
            try:
                s=self.check_state(session)
                if self.session is session and self.ident==session.ident:
                    return dict(s, connected=True)
            except (ValueError,OSError,ConnectionError,futures.TimeoutError) as exc:
                error=str(exc) or '机载数据超时'
        return dict(map_id=ident,map=meta['grid'],connected=False,fresh=False,loc=False,
                    phase='离线地图',depth=None,pose=None,path=[],track=[],goal=None,scan=[],
                    filtered={'valid':False,'reason':'offline'},scan_age=999,revision=None,
                    images={'depth':None,'rgb':None},control=dict(active=False,eligible=False,planned=False,
                    revision=None,velocity=None,bridge='导航桥未连接',message=error or '离线预览'))

    def activate(self, ident):
        with self.switch_lock:
            meta=self.library.metadata(ident)
            if self.ident==ident: return
            if self.session and not self.session.closed:
                s=self.check_state(self.session); c=s['control']
                if c.get('active') or c.get('bridge_connected') or c.get('bridge')!='导航桥未连接':
                    raise ValueError('请先停止导航并关闭导航桥，再切换地图')
                self.session.close()
            self.library.select(ident)
            self.session=None
            self.ident,self.meta,self.error=ident,meta,''

    def connect(self,ident):
        with self.switch_lock:
            self.check_id(ident)
            if self.library.is_sample(ident):
                raise ValueError('这是虚构的示例地图，只能离线查看。请先导入机器人所在场地的地图')
            if self.session and not self.session.closed:
                try:
                    self.check_state(self.session)
                    return
                except Exception:
                    self.session.close()
                    self.session=None
            remote=pc2.prepare(self.library,ident)
            logpath=self.library.storage/'preview.log'
            with logpath.open('wb') as log:
                session=Session(remote,ident,log)
            try:
                s=session.call('state',timeout=75)
                if s.get('map_id')!=ident: raise ValueError('机载地图不匹配，连接已中止')
            except Exception as exc:
                session.close()
                with logpath.open('rb') as log:
                    log.seek(max(0,logpath.stat().st_size-1200))
                    reason=log.read().decode('utf-8',errors='replace').strip()
                self.error=reason or str(exc) or '等待机载预览超时'
                raise ValueError(self.error) from exc
            self.session,self.error=session,''

    def origin(self, data):
        with self.switch_lock:
            self.check_id(data.get('id'))
            session=self.live()
            s=self.check_state(session)
            if s['control']['active'] or s['control'].get('bridge')!='导航桥未连接':
                raise ValueError('设置初始位置前，请停止导航并关闭导航桥')
            values=[data[k] for k in ('x','y','yaw')]
            if data.get('floor_z') is not None: values.append(data['floor_z'])
            result=pc2.origin_command(session.remote,self.ident,values)
            return result.stdout.strip() or '定位已提交'

    def execute(self,op,data):
        if op in ('plan','start'):
            with self.switch_lock:
                self.check_id(data.get('map_id'))
                session=self.live()
                self.check_state(session)
                return session.call(op,data,timeout=10 if op=='plan' else 4)
        return self.live().call(op,data)

    def asset(self,path,requested):
        with self.switch_lock:
            if requested: self.check_id(requested)
            folder=payload.SOURCE if path in PAGES else self.library.directory(self.ident)
            return (folder/ASSETS[path]).read_bytes()


def serve(app):
    class Page(BaseHTTPRequestHandler):
        def send(self,code,body,typ='application/json'):
            self.send_response(code)
            self.send_header('Content-Type',typ);self.send_header('Content-Length',str(len(body)))
            self.send_header('Cache-Control','no-store');self.end_headers()
            self.wfile.write(body)

        def json(self,code,value):
            self.send(code,json.dumps(value,allow_nan=False).encode())

        def valid_host(self): return self.headers.get('Host')=='127.0.0.1:18768'

        def do_GET(self):
            if not self.valid_host(): return self.send_error(403)
            q=urllib.parse.urlsplit(self.path);path=q.path
            try:
                if path in ASSETS:
                    ident=urllib.parse.parse_qs(q.query).get('map_id',[''])[0]
                    return self.send(200,app.asset(path,ident),{'/':'text/html; charset=utf-8','/map.png':'image/png',
                                '/map3d.bin':'application/octet-stream','/cloud3d.js':'application/javascript'}[path])
                if path=='/maps': return self.json(200,dict(active=app.ident,maps=app.library.listing()))
                if path=='/state': return self.json(200,app.state())
                if path in ('/rgb.jpg','/depth.jpg'):
                    data=app.live().call(path[1:-4])
                    return self.send(200,base64.b64decode(data),'image/jpeg') if data else self.send_error(404)
                self.send_error(404)
            except (ValueError,OSError,futures.TimeoutError) as exc:
                self.json(409,dict(error=str(exc) or '机载数据超时'))

        def do_POST(self):
            if (not self.valid_host() or self.headers.get('Origin')!=URL
                    or self.headers.get('X-G1-Operator')!='1'):
                return self.send_error(403)
            try:
                n=int(self.headers.get('Content-Length','0'))
                if self.path=='/maps/import':
                    if not app.import_lock.acquire(blocking=False): raise ValueError('已有地图正在导入')
                    try:
                        with tempfile.TemporaryDirectory(dir=app.library.storage) as folder:
                            files=upload_parts(self.rfile,n,self.headers.get('Content-Type',''),Path(folder))
                            result=app.library.add(files)
                    finally: app.import_lock.release()
                    return self.json(200,result)
                if self.headers.get('Content-Type')!='application/json' or not 0<n<=2048:
                    raise ValueError('请求格式无效')
                data=json.loads(self.rfile.read(n))
                if not isinstance(data,dict): raise ValueError('请求格式无效')
                if self.path=='/maps/activate': app.activate(data.get('id')); result=dict(id=app.ident)
                elif self.path=='/maps/connect': app.connect(data.get('id')); result=dict(message='机器人预览已连接')
                elif self.path=='/maps/origin': result=dict(message=app.origin(data))
                elif self.path in POST: result=app.execute(POST[self.path],data)
                else: return self.send_error(404)
                self.json(200,result)
            except (ValueError,TypeError,KeyError,OSError,subprocess.SubprocessError,futures.TimeoutError,ImportError) as exc:
                self.json(400,dict(error=str(exc) or '机载数据超时'))
        def log_message(self,*args): pass

    server=ThreadingHTTPServer(('127.0.0.1',18768),Page)
    with server:
        print('地图控制台 '+URL,flush=True)
        if '--no-browser' not in sys.argv: webbrowser.open(URL)
        try: server.serve_forever()
        except KeyboardInterrupt: pass
        finally:
            if app.session: app.session.close()


def main():
    library=MapLibrary(ROOT,settings.data_dir())
    if '--selected' in sys.argv:
        print(library.active())
        return
    # A second launcher reopens the existing desktop server.
    try:
        with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(URL+'/maps',timeout=1) as response:
            if 'maps' in json.load(response):
                if '--no-browser' not in sys.argv: webbrowser.open(URL)
                return
    except (OSError,ValueError): pass
    serve(ConsoleMaps(library))

if __name__=='__main__': main()
