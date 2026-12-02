import json
import urllib.request
import time
import rospy
from std_msgs.msg import Empty, String

from pathlib import Path
from lease import update

# Revoke unexpired worker permits even when the web server is unreachable.
for record in (Path(__file__).resolve().parent.parent).glob('*/operator-runs/*/lease.json'):
    try:
        item=json.loads(record.read_text())
        if item.get('token') and item.get('until',0)>time.monotonic():
            update(record.parent,'',0.)
    except (OSError,ValueError):
        continue
url='http://127.0.0.1:18768'
req=urllib.request.Request(url+'/stop',data=b'{}',headers={'Content-Type':'application/json','Origin':url,'X-G1-Operator':'1'})
try:
    with urllib.request.urlopen(req,timeout=1) as response:
        print('控制台已撤销本次开始授权',flush=True)
except OSError:
    print('控制台未应答，直接请求导航桥取消',flush=True)
rospy.init_node('operator_cancel_only',anonymous=True)
stop=rospy.Publisher('/hiking_nav/cancel',Empty,queue_size=2)
deadline=time.monotonic()+1
while not stop.get_num_connections() and time.monotonic()<deadline: time.sleep(.04)
if not stop.get_num_connections(): raise SystemExit('导航桥未连接，无法核实停车。如仍在运动，请使用现场急停')
for _ in range(4):
    stop.publish(Empty())
    time.sleep(.07)
for _ in range(8):
    try: state=json.loads(rospy.wait_for_message('/hiking_nav/state',String,timeout=.25).data)
    except rospy.ROSException: continue
    if state.get('goal') is None and state.get('vx')==state.get('wz')==0:
        print('导航桥已清空目标，线速度和角速度指令均为零')
        break
else: raise SystemExit('未收到导航零速反馈，如仍在运动，请使用现场急停')
