"""Inputs shared by the corridor costmaps, operator console and velocity bridge."""
import math
import os
import threading
import time

SCAN = '/corridor_navigation/scan'
CLEARING = '/corridor_navigation/observed_rays'
HIGH = '/corridor_navigation/scan_high'
STATUS = '/corridor_navigation/filter_status'
PRODUCER = '/corridor_operator_preview'



def planning_rays(xyz, ground, obstacles, ranges):
    """Project high obstacles and bounded cleaning rays. Unobserved beams stay infinite."""
    import numpy as np
    from ground_filter import project_scan
    high = project_scan(xyz, obstacles & (xyz[:, 2] >= -.35) & (xyz[:, 2] <= .15))
    floor_ranges = project_scan(xyz, ground)
    # A ground return proves free space only up to its measured range.
    # Never clear beyond a nearer retained obstacle or a nearer floor return.
    return high, np.minimum(floor_ranges, ranges)


def filter_reason(frame, received, monotonic_now, ros_now, ttl):
    if not frame.get('valid'):
        return frame.get('reason') or '等待去地面扫描'
    stamp = frame.get('cloud_stamp')
    if (not isinstance(stamp, (float, int)) or not math.isfinite(stamp)
            or not -.03 <= ros_now - stamp < ttl or not 0 <= monotonic_now - received < ttl):
        return '去地面扫描已过期'
    return ''


def wiring(ros, master):
    selected = os.environ['G1_MAP_ID']
    if ros.get_param('/g1_operator/localized_map','') != selected:
        return '请先在所选地图上指定机器人位置和朝向，完成定位',False
    expected = os.path.expanduser('~/wk_maps/operator_maps/'+selected+'/nav_occupancy.yaml')
    if (ros.get_param('/g1_operator/map_id','') != selected
            or ros.get_param('/map_server/operator_map_path','') != expected):
        return '机载规划器加载的地图不一致',False
    published, subscribed, services = (dict(group) for group in master.getSystemState())
    planner, bridge = '/move_base', '/wk_hiking_bridge'
    if any(set(published.get(topic, ())) != {PRODUCER} for topic in (SCAN, CLEARING, HIGH)):
        return '等待现场控制台的去地面扫描发布器', False
    for layer in ('global_costmap', 'local_costmap'):
        root = planner + '/' + layer + '/obstacle_layer/'
        if (set(ros.get_param(root+'observation_sources', '').split()) != {'2dscan','observed_rays'}
                or ros.get_param(root+'2dscan/topic', '') != SCAN
                or ros.get_param(root+'observed_rays/topic', '') != CLEARING):
            return '规划器仍使用旧配置，请先关闭原规划窗口再打开新版预览', False
    if (planner not in services.get(planner+'/make_plan', ())
            or any(planner not in subscribed.get(t, ()) for t in (SCAN, CLEARING))
            or any(n in subscribed.get(t, ()) for n in (planner, '/static_planner')
                   for t in ('/scan','/scan_high'))):
        return '等待规划器订阅去地面扫描', False
    bridge_ok = (all(bridge in subscribed.get(t, ()) for t in (SCAN, HIGH))
                 and all(bridge not in subscribed.get(t, ()) for t in ('/scan','/scan_high')))
    return '', bridge_ok


class PlanningGate:
    def __init__(self, ros, ttl):
        import rosgraph
        self.ros, self.ttl = ros, ttl
        self.lock = threading.Lock()
        self.frame = {}
        self.received = 0.
        self.first_valid = None
        self.costmap_stamp = {key:0. for key in ('global_costmap','local_costmap')}
        from nav_msgs.msg import OccupancyGrid
        from map_msgs.msg import OccupancyGridUpdate
        self.costmap_subs = []
        for key in self.costmap_stamp:
            topic = '/move_base/' + key + '/costmap'
            for name, kind in ((topic, OccupancyGrid), (topic+'_updates', OccupancyGridUpdate)):
                self.costmap_subs.append(ros.Subscriber(name,kind,self.on_costmap,
                                                       callback_args=key,queue_size=1))
        self.graph = ('等待规划器连线', False)
        self.checked = 0.
        master = rosgraph.Master(ros.get_name())
        def monitor():
            while not ros.is_shutdown():
                try:
                    result = wiring(ros, master)
                except Exception:
                    result = ('无法核对规划器连线', False)
                with self.lock:
                    self.graph, self.checked = result, time.monotonic()
                time.sleep(.75)
        threading.Thread(target=monitor, daemon=True).start()

    def on_costmap(self, msg, key):
        if msg._connection_header.get('callerid') == '/move_base':
            with self.lock:
                self.costmap_stamp[key] = msg.header.stamp.to_sec()

    def update(self, frame):
        with self.lock:
            now = time.monotonic()
            if not frame.get('valid'):
                self.first_valid = None
            elif self.first_valid is None or now-self.received >= self.ttl:
                self.first_valid = frame.get('cloud_stamp')
            self.frame = {k:frame.get(k) for k in ('valid','reason','cloud_stamp')}
            self.received = now

    def reason(self, require_bridge=False):
        with self.lock:
            now = time.monotonic()
            if now-self.checked > 3:
                return '规划器连线状态已过期'
            problem, bridge_ok = self.graph
            if problem:
                return problem
            problem = filter_reason(self.frame,self.received,now,self.ros.Time.now().to_sec(),self.ttl)
            if problem:
                labels = {'ambiguous_or_unsupported_floor':'地面高度或支撑点与实测参考不符',
                          'competing_lower_surface':'检测到不同高度的表面',
                          'missing_independent_floor_reference':'当前位置缺少参考地面',
                          'insufficient_ground_samples':'地面采样不足'}
                return '去地面扫描不可用 · '+labels.get(problem,problem)
            ros_now = self.ros.Time.now().to_sec()
            if self.first_valid is None or any(
                    stamp < self.first_valid or not -.03 <= ros_now-stamp < 2.
                    for stamp in self.costmap_stamp.values()):
                return '等待全局和局部代价地图接收本轮去地面扫描'
            if require_bridge and not bridge_ok:
                return '等待导航桥订阅去地面扫描'
            return ''
