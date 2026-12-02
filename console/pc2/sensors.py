import json, os, time, math, threading
from collections import deque
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
from control import Console
from map_profile import MapProfile, grid_free, verify_grid
profile = MapProfile()
import rospy, tf2_ros
from tf.transformations import euler_from_quaternion
from fastlio.srv import SlamReLoc
from nav_msgs.srv import GetPlan
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped

rospy.init_node('corridor_operator_preview')
buf=tf2_ros.Buffer(); listener=tf2_ros.TransformListener(buf)
lock=threading.RLock(); plan_lock=threading.Lock()
state=dict(map_id=profile.id,pose=None,track=[],phase=None,depth=None,cmd=None,loc=False,goal=None,path=[],revision=0)
trail=deque(maxlen=3000); icp=[0,False];last_stamp=0;last_change=0
base=Path(os.environ.get('G1_HIKING_RUNS') or Path.home()/'g1_hiking/runs')
boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
def on_icp(m):
    icp[:]=[time.monotonic(),bool(json.loads(m.data)['ok'])]
sub=rospy.Subscriber('/localizer/icp_status',String,on_icp,queue_size=3)
grid=rospy.wait_for_message('/map_2d',OccupancyGrid,timeout=20)
verify_grid(profile,grid)
from ground_scan_shadow import CLOUD_TTL, Shadow
from planning_scan import PlanningGate
planning_gate = PlanningGate(rospy, CLOUD_TTL)
console=Console(grid, planning_gate)
meta=profile.meta
state['map']=[*meta['origin'][:2],meta['resolution'],meta['width'],meta['height']]
state['map_yaw']=meta['origin'][2]
def msg(x,y):
    z=PoseStamped();z.header.frame_id='map';z.pose.position.x=x;z.pose.position.y=y;z.pose.orientation.w=1;return z
planner=rospy.ServiceProxy('/move_base/make_plan',GetPlan)
def plan(x,y):
    with plan_lock:
        epoch=console.origin_epoch()
        rev=console.reset_plan()
        with lock:
            state.update(goal=None,path=[])
        try:
            with lock:
                if not state['loc'] or time.time()-state.get('updated',0)>1:
                    raise ValueError('实时定位尚未就绪')
                start=list(state['pose'])
            if not grid_free([[x,y]],grid)[0]:
                raise ValueError('目标在障碍或未知区域，请点选通道')
            problem = planning_gate.reason()
            if problem: raise ValueError(problem)
            poses=planner(msg(*start[:2]),msg(x,y),0.).plan.poses
            path=[[p.pose.position.x,p.pose.position.y] for p in poses]
            if len(path)<2 or math.dist(path[-1],[x,y])>.06:
                raise ValueError('未找到可达目标的路线')
            problem = planning_gate.reason()
            if problem: raise ValueError(problem)
            with console.lock:
                console.save_plan(rev,start,[x,y],path,epoch)
                with lock: state.update(goal=[x,y],path=path,revision=rev)
            return len(path)
        except Exception as exc:
            with console.lock:
                if rev==console.rev: console.message='规划失败 · '+str(exc)
            raise
def monitor():
    import rosgraph
    global last_stamp,last_change
    master_api=rosgraph.Master('/corridor_operator_preview')
    next_run=0;next_master=0;master_fails=0;run=None;epoch=console.origin_epoch()
    while not rospy.is_shutdown():
        now=time.monotonic();p=None
        if now>=next_master:
            next_master=now+2.0
            try:
                sys_state=master_api.getSystemState()
                alive={n for group in sys_state[:2] for _,subs in group for n in subs}
                master_fails=0 if '/localizer_node' in alive else master_fails+1
            except Exception:
                master_fails+=1
            if master_fails>=3:
                rospy.signal_shutdown('机载预览核心节点已退出')
                break
        try:
            tr=buf.lookup_transform('map','base_link',rospy.Time(0));ts=tr.header.stamp.to_nsec()
            if ts!=last_stamp:last_stamp=ts;last_change=now
            v=tr.transform.translation;q=tr.transform.rotation
            p=[v.x,v.y,euler_from_quaternion([q.x,q.y,q.z,q.w])[2]]
        except tf2_ros.TransformException:pass
        ok=p is not None and now-last_change<.55 and icp[1] and now-icp[0]<2.5
        current = console.origin_epoch()
        if epoch!=current:
            with console.lock:
                if console.worker:
                    console.stop('已重新定位，请重新选点')
                else:
                    console.reset_plan()
                    console.message='已重新定位，请重新选点'
                with lock:
                    trail.clear()
                    state.update(goal=None,path=[],pose=None,loc=False,revision=console.rev)
            ground_filter._survey.cache_clear()
            epoch=current
        registered=rospy.get_param_cached('/g1_operator/localized_map','pending')
        ok = ok and registered == profile.id
        if now>=next_run:
            dirs=sorted(base.glob('direct_live_r*/launch.json'),reverse=True);run=None
            if dirs and json.loads(dirs[0].read_text()).get('boot_id')==boot:run=dirs[0].parent/'session'
            next_run=now+3
        phase='未取得实时状态';depth=None;cmd=None
        try:
            data=json.loads((run/'status.json').read_text());a=data['last_author_status']
            if (run/'result.json').exists():phase='会话已结束'
            elif now-a['received_at']<3:phase=a['phase'];depth=a.get('depth',{}).get('ok');cmd=a.get('manual_command')
        except (TypeError,ValueError,OSError,KeyError):pass
        with lock:
            if ok:
                state['pose']=p
                if not trail or math.hypot(trail[-1][0]-p[0],trail[-1][1]-p[1])>=.025:trail.append(p[:2])
            state.update(track=list(trail),loc=ok,phase=phase,depth=depth,cmd=cmd,updated=time.time())
        time.sleep(.25)
from sensor_msgs.msg import LaserScan, PointCloud2
import ground_filter

os.environ['G1_FLOOR_SURVEY_CSV'] = str(profile.floor)
filtered_at = 0.
filtered_frame = dict(valid=False, reason='starting')

def filtered_message(frame):
    global filtered_frame, filtered_at
    planning_gate.update(frame)
    with lock:
        filtered_frame = frame
        filtered_at = time.monotonic()

preview_filter = Shadow(rospy, tf2_ros, ground_filter, PointCloud2, LaserScan, String, view_sink=filtered_message, navigation=True)

def scan_message(m):
    if m.header.frame_id.lstrip('/')!='base_link':return
    pts=[[round(v*math.cos(m.angle_min+i*m.angle_increment),3),round(v*math.sin(m.angle_min+i*m.angle_increment),3)] for i,v in enumerate(m.ranges) if .20<=v<=12]
    with lock:state.update(scan=pts,scan_when=time.time(),scan_stamp=m.header.stamp.to_sec())
scan_sub=rospy.Subscriber('/scan',LaserScan,scan_message,queue_size=1)
def snapshot():
    control=console.status()
    with lock:
        layer = filtered_frame
        if layer['valid'] or layer.get('cloud3d'):
            age = max(time.monotonic()-filtered_at, rospy.Time.now().to_sec()-layer['cloud_stamp'])
            layer = dict(layer, age=age) if 0 <= age < CLOUD_TTL else dict(valid=False, reason='stale_cloud')
        return dict(state, filtered=layer, control=control, fresh=time.time()-state.get('updated',0)<2,
                    scan_age=time.time()-state.get('scan_when',0),
                    images={n:round(time.time()-Path(n+'.jpg').stat().st_mtime,1)
                            if Path(n+'.jpg').exists() else None for n in ('depth','rgb')})

class Handler(BaseHTTPRequestHandler):
    def send(self,status,data,typ):
        self.send_response(status);self.send_header('Content-Type',typ);self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
    def parse_request(self):
        if not super().parse_request():return False
        if self.client_address[0] != '127.0.0.1':
            self.send_error(403);return False
        return True
    def do_GET(self):
        path=urlsplit(self.path).path
        if path=='/state':
            return self.send(200,json.dumps(snapshot()).encode(),'application/json')
        if path in ('/depth.jpg','/rgb.jpg'):
            f=Path(path[1:]);return self.send(200,f.read_bytes(),'image/jpeg') if f.exists() else self.send_error(404)
        if path in ('/','/map.png','/map3d.bin','/cloud3d.js'):
            f=(profile.directory/path[1:] if path in ('/map.png','/map3d.bin') else Path('index.html' if path=='/' else path[1:]))
            return self.send(200,f.read_bytes(),'text/html; charset=utf-8' if path=='/' else {'/map.png':'image/png','/cloud3d.js':'application/javascript','/map3d.bin':'application/octet-stream'}[path])
        self.send_error(404)
    def do_POST(self):
        if (self.headers.get('Host')!='127.0.0.1:18768' or self.headers.get('Origin')!='http://127.0.0.1:18768' or
                self.headers.get('Content-Type')!='application/json' or self.headers.get('X-G1-Operator')!='1'):
            return self.send_error(403)
        try:
            n=int(self.headers.get('Content-Length',0))
            if not 0<n<512: raise ValueError('请求无效')
            data=json.loads(self.rfile.read(n))
            if self.path=='/goal': result={'points':plan(float(data['x']),float(data['y']))}
            elif self.path=='/start': result=console.start(data)
            elif self.path=='/stop': result=console.stop()
            elif self.path=='/beat': result=console.beat(data)
            else:return self.send_error(404)
            self.send(200,json.dumps(result).encode(),'application/json')
        except Exception as exc:
            self.send(400,json.dumps({'error':str(exc)}).encode(),'application/json')
    def log_message(self,*args):pass
threading.Thread(target=monitor,daemon=True).start()
server=ThreadingHTTPServer(('127.0.0.1',18768),Handler)
def close_console():
    try:
        with console.lock:
            if console.worker: console.stop('控制台已关闭')
    finally:
        threading.Thread(target=server.shutdown,daemon=True).start()
rospy.on_shutdown(close_console)
if os.environ.get('G1_OPERATOR_STDIO')=='1':
    import operator_io
    def desktop_session():
        try:
            operator_io.serve(snapshot,plan,console)
        finally:
            server.shutdown()
    threading.Thread(target=desktop_session,daemon=True).start()
try:
    server.serve_forever(poll_interval=.15)
finally:
    server.server_close()



