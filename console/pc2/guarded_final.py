"""Guard one WK/Hiking corridor goal. Run in the shell of the active ROS master."""
import argparse
import json
import math
from pathlib import Path
import time


from lease import permit


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def span(points):
    return math.hypot(max(p[0] for p in points) - min(p[0] for p in points),
                      max(p[1] for p in points) - min(p[1] for p in points))


def path_distance(p, path):
    nearest = math.inf
    for a, b in zip(path, path[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx * dx + dy * dy
        t = 0 if not length2 else min(1., max(0., ((p[0]-a[0])*dx + (p[1]-a[1])*dy) / length2))
        nearest = min(nearest, distance(p, (a[0]+t*dx, a[1]+t*dy)))
    return nearest


def load_plan(file):
    plan = json.loads(file.read_text())
    start, goal, path = plan['start'], plan['goal'], plan['path']
    if (len(start) != 3 or len(goal) != 2 or len(path) < 2 or
            any(len(p) != 2 for p in path) or
            not all(math.isfinite(v) for p in [start, goal] + path for v in p)):
        raise ValueError('invalid map path')
    length = sum(distance(a, b) for a, b in zip(path, path[1:]))
    if (distance(path[0], start) > .10 or
            distance(path[-1], goal) > .08 or not .4 <= plan['gap_center'] or
            not 0 < length <= 8.5):
        raise ValueError('goal, path endpoints, length or clearance outside this trial')
    return start, goal, path, length


def main():
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String, Empty
    import rospy

    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('session', type=Path, help='active direct-live session directory')
    args.add_argument('--plan', type=Path, default=Path('live_preplan.json'))
    args.add_argument('--token', required=True)
    options = args.parse_args()
    session = options.session.resolve(strict=True)
    start, goal, path, length = load_plan(options.plan)
    plan_epoch = json.loads(options.plan.read_text()).get('origin_epoch')
    max_seconds = min(60., 20. + 3. * length / .50)   # 20 s: turn, align, short last step
    max_displacement = length + .28
    latest = {}
    def on_state(msg):
        latest['bridge'] = (time.monotonic(), json.loads(msg.data))
    def on_odom(msg):
        p = msg.pose.pose.position
        latest['odom'] = (time.monotonic(), (p.x, p.y))
    rospy.init_node('corridor_guarded_trial', anonymous=True)
    from planning_scan import STATUS, filter_reason
    from ground_scan_shadow import CLOUD_TTL
    def on_filter(msg):
        try:
            frame = json.loads(msg.data)
        except ValueError:
            frame = {}
        latest['filter'] = (time.monotonic(), frame)
    filter_sub = rospy.Subscriber(STATUS, String, on_filter, queue_size=1)
    sub = rospy.Subscriber('/hiking_nav/state', String, on_state, queue_size=1)
    odom_sub = rospy.Subscriber('/slam_odom', Odometry, on_odom, queue_size=1)
    pub = rospy.Publisher('/hiking_nav/goal', PoseStamped, queue_size=1)
    stop = rospy.Publisher('/hiking_nav/cancel', Empty, queue_size=1)

    def sample():
        if not plan_epoch or rospy.get_param_cached('/g1_operator/origin_epoch','initial') != plan_epoch:
            raise RuntimeError('地图已重新定位，请重新选点')
        with permit(options.plan.parent, options.token):
            pass
        now = time.monotonic()
        received, frame = latest.get('filter', (0., {}))
        problem = filter_reason(frame, received, now, rospy.Time.now().to_sec(), CLOUD_TTL)
        if problem:
            raise RuntimeError('去地面扫描不可用 · '+problem)
        ts, r = latest.get('bridge', (0., {}))
        t_odom, odom = latest.get('odom', (0., None))
        s = json.loads((session/'status.json').read_text())
        a = s.get('last_author_status') or {}
        if (rospy.is_shutdown() or (session/'result.json').exists() or s.get('reason') or
                not 0 <= now-a.get('received_at', 0) <= 2.4 or
                a.get('phase') != 'AUTO_NAV' or not a.get('depth', {}).get('ok') or
                not a.get('nav', {}).get('ok')):
            raise RuntimeError('Hiking unavailable, unhealthy or out of AUTO_NAV')
        if (now-ts > .4 or now-t_odom > .4 or not r.get('health') or not r.get('sent') or
                not r.get('loc_ok') or not 0 <= r['pose_age'] <= .3):
            raise RuntimeError('stale or unhealthy bridge / odometry')
        if not all(math.isfinite(v) for v in list(odom) + list(r['pose']) + [r['vx'], r['wz']]):
            raise RuntimeError('invalid motion data')
        icp = r.get('icp') or {}
        if not icp.get('ok') or not 0 <= icp.get('corr_m', math.inf) <= .10:
            raise RuntimeError('map registration missing or correction above 0.10 m')
        return r, odom, a

    def clear(r):
        if not r['fwd_clear'] or not r['turn_clear'] or r['why'].startswith('blocked'):
            raise RuntimeError('obstacle stop')

    def idle(r, a):
        return (r['goal'] is None and r['why'] == 'no_goal' and
                r['vx'] == r['wz'] == a['nav']['vx'] == a['nav']['wz'] == 0)

    window = []
    end = time.monotonic()+32.
    while time.monotonic() < end:
        time.sleep(.08)
        try:
            r, o, a = sample()
            clear(r)
        except RuntimeError:
            window.clear()
            continue
        if not idle(r, a):
            raise RuntimeError('another command active')
        now = time.monotonic()
        window = [s for s in window if now-s[0] <= 8.2]
        window.append((now, r['pose'][:2], o))
        if (now-window[0][0] >= 8. and span([s[1] for s in window]) < .06 and
                span([s[2] for s in window]) < .035):
            break
    else:
        raise RuntimeError('no stable simultaneous idle window; no goal sent')

    r, o0, a = sample()
    clear(r)
    p0 = r['pose']
    if (not idle(r, a) or not pub.get_num_connections() or not stop.get_num_connections() or
            distance(p0, start) > .15 or abs(math.remainder(p0[2]-start[2], 2*math.pi)) > .18):
        raise RuntimeError('start no longer matches plan')
    from nav_msgs.srv import GetPlan
    source, endpoint = PoseStamped(), PoseStamped()
    for item, xy in ((source,p0),(endpoint,goal)):
        item.header.frame_id='map'
        item.pose.position.x,item.pose.position.y=xy[:2]
        item.pose.orientation.w=1.
    current_path=rospy.ServiceProxy('/move_base/make_plan', GetPlan)(source,endpoint,0.).plan.poses
    if len(current_path)<2 or distance((current_path[-1].pose.position.x,current_path[-1].pose.position.y),goal)>.06:
        raise RuntimeError('no current live route before publish')
    fresh = [(v.pose.position.x, v.pose.position.y) for v in current_path]
    if (any(path_distance(v, path) > .08 for v in fresh) or
            any(path_distance(v, fresh) > .08 for v in path)):
        raise RuntimeError('route changed; select and review a new plan')
    r,_,a=sample()
    clear(r)
    if not idle(r,a):
        raise RuntimeError('no longer idle before publish')
    before_id = r['nav']['goal_id']
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = rospy.Time.now()
    msg.pose.position.x, msg.pose.position.y = goal
    # This bridge interprets an unset orientation as no terminal yaw request.
    began = time.monotonic()
    goal_id = None
    last_state = None
    succeeded = False
    print('start', p0, 'goal', goal, 'path_m', length, 'limit_s', max_seconds,
          'max_displacement_m', max_displacement, flush=True)
    try:
        with permit(options.plan.parent, options.token):
            pub.publish(msg)
        while time.monotonic()-began < max_seconds:
            time.sleep(.035)
            r, o, a = sample()
            p = r['pose']
            clear(r)
            if abs(distance(p, p0)-distance(o, o0)) > .10:
                raise RuntimeError('map and odometry displacement disagree')
            # /hiking_nav/plan has no goal_id and can carry rejected candidates.
            # Use only the fresh, goal-checked preplan corridor for this trial.
            if path_distance(p, path) > .18 or max(distance(p, p0), distance(o, o0)) > max_displacement:
                raise RuntimeError('outside trial route or displacement budget')
            gid = r['nav']['goal_id']
            if r['goal'] is None:
                if goal_id is not None or time.monotonic()-began > 2 or r['vx'] or r['wz']:
                    raise RuntimeError('target lost or no acknowledgment')
                continue
            if (distance(r['goal'], goal) > .005 or gid is None or gid == before_id or
                    (goal_id is not None and gid != goal_id)):
                raise RuntimeError('goal identity changed')
            goal_id = gid
            if r['why'] != last_state:
                print('state', r['why'], 'goal_id', gid, 'pose', p, 'cmd', r['vx'], r['wz'], flush=True)
                last_state = r['why']
            if r['why'] == 'arrived':
                if distance(p, goal) > .25 or r['vx'] or r['wz']:
                    raise RuntimeError('arrival inconsistent with measured pose or command')
                print('arrived', gid, 'error_m', distance(p, goal), flush=True)
                succeeded = True
                break
        if not succeeded:
            raise RuntimeError('trial timed out')
    finally:
        for _ in range(4):
            stop.publish(Empty())
            time.sleep(.1)
        print('cancel sent', flush=True)
    end = time.monotonic()+6.
    stopped = []
    while time.monotonic() < end:
        time.sleep(.08)
        r, o, a = sample()
        if not idle(r, a) or distance(r['pose'], goal) > .25:
            stopped.clear()
            continue
        now = time.monotonic()
        stopped = [s for s in stopped if now-s[0] <= 2.2]
        stopped.append((now, o, r['pose']))
        if (now-stopped[0][0] >= 2 and span([s[1] for s in stopped]) <= .035 and
                span([s[2] for s in stopped]) <= .06):
            print('arrival and stationary hold verified', 'map_error_m', distance(r['pose'], goal),
                  'odometry_span_m', span([s[1] for s in stopped]), flush=True)
            return
    raise RuntimeError('arrival observed; stationary hold not verified')


if __name__ == '__main__':
    main()

