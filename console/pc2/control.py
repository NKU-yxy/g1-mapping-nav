import json
import os
import math
import secrets
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rospy
from scipy.spatial import cKDTree
from std_msgs.msg import Empty, String

import lease

ROOT = Path(__file__).resolve().parent
JOBS = ROOT / 'operator-runs'

class Console:
    def __init__(self, grid, planning_gate):
        self.planning_gate = planning_gate
        self.lock = threading.RLock()
        self.rev = secrets.token_hex(12)
        self.plan = self.worker = self.folder = self.owner = None
        self.until = 0.
        self.message = '等待点选目标'
        self.bridge = {}
        self.bridge_at = 0.
        self.stop_pub = rospy.Publisher('/hiking_nav/cancel', Empty, queue_size=2)
        self.sub = rospy.Subscriber('/hiking_nav/state', String, self.on_bridge, queue_size=1)
        info = grid.info
        self.size = info.resolution
        y,x = np.where(np.array(grid.data).reshape(info.height,info.width) != 0)
        self.ox,self.oy=info.origin.position.x,info.origin.position.y
        self.extent=np.array([info.width,info.height])*self.size
        self.cells = np.c_[(x+.5)*self.size,(y+.5)*self.size]
        self.tree = cKDTree(self.cells)
        threading.Thread(target=self.watch,daemon=True).start()

    def on_bridge(self,m):
        with self.lock:
            self.bridge = json.loads(m.data)
            self.bridge_at = time.monotonic()

    def reset_plan(self):
        with self.lock:
            if self.worker is not None:
                raise ValueError('请先停止当前导航')
            self.rev = secrets.token_hex(12)
            self.plan = None
            self.message = '正在计算路线'
            return self.rev

    def save_plan(self, rev, start, goal, path, epoch):
        sampled = np.concatenate([np.linspace(a,b,max(2,int(math.dist(a,b)/.01)+2)) for a,b in zip(path,path[1:])])
        local = sampled - [self.ox,self.oy]  # nav_occupancy is axis aligned
        gap = float(np.minimum(local,self.extent-local).min())
        if len(self.cells):
            k = min(12,len(self.cells))
            _,idx = self.tree.query(local,k=list(range(1,k+1)))
            gap = min(gap,float(np.min(np.linalg.norm(np.maximum(np.abs(local[:,None]-self.cells[idx])-self.size/2,0),axis=2))))
        length = sum(math.dist(a,b) for a,b in zip(path,path[1:]))
        with self.lock:
            if not epoch or rev != self.rev or epoch != self.origin_epoch(): raise ValueError('地图已重新定位，请重新选点')
            self.plan = dict(start=start, goal=goal, path=path, gap_center=gap, origin_epoch=epoch)
            self.message = '规划成功 · %.2f 米 · 路线中心最小净空 %.2f 米' % (length,gap)
            if gap < .40 or not 0 < length <= 8.5:
                self.message += ' · 超出本轮行走范围'
            return self.plan

    def session(self):
        runs = Path(os.environ.get('G1_HIKING_RUNS') or Path.home()/'g1_hiking/runs')
        boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        for p in sorted(runs.glob('direct_live_r*/launch.json'),reverse=True):
            d = p.parent/'session'
            if json.loads(p.read_text()).get('boot_id') != boot: continue
            if (d/'result.json').exists(): continue
            status = json.loads((d/'status.json').read_text())
            a = status.get('last_author_status') or {}
            if (not status.get('reason') and 0 <= time.monotonic()-a.get('received_at',0) < 2.4
                    and a.get('phase')=='AUTO_NAV' and a.get('nav',{}).get('ok') and a.get('depth',{}).get('ok')):
                return d
        raise ValueError('现场 Hiking 尚未进入可用的 AUTO_NAV，或深度数据未就绪')

    def start(self, data):
        with self.lock:
            if self.worker or not self.plan or data.get('revision') != self.rev:
                raise ValueError('请重新选点并确认本次路线')
            if not self.ready(): raise ValueError('导航桥未就绪、前方受阻或路线超出范围')
            session = self.session()
            token = secrets.token_hex(16)
            folder = JOBS/token
            folder.mkdir(parents=True)
            (folder/'plan.json').write_text(json.dumps(self.plan))
            owner = data['owner']
            if not isinstance(owner,str) or not 16 <= len(owner) <= 64: raise ValueError('操作页面无效')
            self.until = time.monotonic()+1.8
            lease.update(folder,token,self.until)
            with (folder/'run.log').open('w') as log:
                self.worker = subprocess.Popen([sys.executable,'-u',str(ROOT/'guarded_final.py'),str(session),
                    '--plan',str(folder/'plan.json'),'--token',token],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            self.folder,self.owner,self.token = folder,owner,token
            self.message = '已收到现场开始指令，等待连续 8 秒静止检查'
            return {'ok':True}

    @staticmethod
    def origin_epoch():
        selected = os.environ['G1_MAP_ID']
        registered = rospy.get_param_cached('/g1_operator/localized_map','')
        if registered != selected:
            return None
        return rospy.get_param_cached('/g1_operator/origin_epoch','initial')

    def ready(self):
        p=self.plan
        r=self.bridge
        return bool(p and p.get('origin_epoch')==self.origin_epoch() and not self.planning_gate.reason(require_bridge=True) and not self.worker and p['gap_center']>=.40 and
                    0<sum(math.dist(a,b) for a,b in zip(p['path'],p['path'][1:]))<=8.5 and
                    time.monotonic()-self.bridge_at<.4 and r.get('health') and r.get('sent') and
                    r.get('loc_ok') and r.get('fwd_clear') and r.get('turn_clear') and r.get('why')=='no_goal')

    def beat(self, data):
        with self.lock:
            if self.worker and self.owner and self.owner==data.get('owner') and time.monotonic()<self.until:
                self.until=time.monotonic()+1.8
                lease.update(self.folder,self.token,self.until)
        return {'ok':True}

    def stop(self, reason='现场已取消'):
        with self.lock:
            if self.folder and self.worker: lease.update(self.folder,'',0)
            self.owner=None
            self.plan=None
            self.rev=secrets.token_hex(12)
            self.message=reason
            if self.stop_pub.get_num_connections():
                self.stop_pub.publish(Empty())
                self.message+=' · 已发送取消'
            else: self.message+=' · 导航桥未连接'
            return {'ok':True}

    def watch(self):
        while not rospy.is_shutdown():
            with self.lock:
                if self.worker:
                    if self.owner:
                        problem = self.planning_gate.reason(require_bridge=True)
                        if problem: self.stop(problem)
                    if self.owner and time.monotonic()>=self.until: self.stop('操作页面失联')
                    rc=self.worker.poll()
                    if rc is not None:
                        last=(self.folder/'run.log').read_text(errors='replace').splitlines()
                        if self.owner:
                            self.stop('已到达并完成静止检查' if rc==0 else '任务中止 · '+(last[-1] if last else str(rc)))
                        self.worker=None
            time.sleep(.08)

    def status(self):
        with self.lock:
            r=self.bridge if time.monotonic()-self.bridge_at<.5 else {}
            fresh=bool(r)
            idle=(fresh and r.get('goal') is None and r.get('vx')==0 and r.get('wz')==0 and r.get('why')=='no_goal')
            return dict(revision=self.rev,eligible=self.ready(),message=self.message,active=bool(self.worker),
                        planned=self.plan is not None,bridge_connected=fresh,scan_issue=self.planning_gate.reason(require_bridge=bool(self.bridge)),bridge=('导航指令为零' if idle else r.get('why','导航桥未连接')),
                        velocity=[r.get('vx'),r.get('wz')] if fresh else None)
