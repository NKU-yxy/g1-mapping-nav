import json
import math
import os
import queue
import time
import tf2_ros
from map_profile import MapProfile
import rospy
from fastlio.srv import SlamReLoc
from std_msgs.msg import String

rospy.init_node('operator_origin_registration',anonymous=True)
profile=MapProfile()
best=json.loads((profile.runtime/'live_origin_fit.json').read_text())[0]
if best['inliers']<.75 or best['median']>.1:
    raise SystemExit('当前点云与所选地图的起始位置不匹配')
buf=tf2_ros.Buffer()
listener=tf2_ros.TransformListener(buf)
events=queue.Queue()
sub=rospy.Subscriber('/localizer/icp_status',String,lambda m:events.put(m.data),queue_size=20)
time.sleep(.15)
while not events.empty():
    try: events.get_nowait()
    except queue.Empty: break
sent_at=rospy.Time.now()
try:
    rospy.wait_for_service('/slam_reloc',timeout=5)
    reply=rospy.ServiceProxy('/slam_reloc',SlamReLoc)(str(profile.cloud),*best['seed'])
except rospy.ROSException as exc:
    raise SystemExit('重定位服务不可用，请重新连接机器人预览') from exc
if (hasattr(reply,'success') and not reply.success) or getattr(reply,'status',1)==0:
    raise SystemExit('地图重定位请求被拒绝')
end=time.monotonic()+14
last_attempt=None
confirmed=0
saw_reloc=False
while time.monotonic()<end:
    try: raw=events.get(timeout=min(2.,max(.05,end-time.monotonic())))
    except queue.Empty: continue
    try: data=json.loads(raw)
    except ValueError: continue
    if data.get('kind')=='reloc':
        saw_reloc=True
        if not data.get('ok'):
            score=data.get('score',-1)
            detail=f'（ICP 得分 {score:.3f}）' if isinstance(score,(int,float)) and score>=0 else ''
            raise SystemExit('机载重定位配准未通过'+detail+'，请核对标点位置与朝向')
        continue
    if not saw_reloc and last_attempt is None and not data.get('ok'):
        continue
    if data.get('kind')=='track' and data.get('ok') and data.get('corr_m',1)<=.10:
        try:
            tr=buf.lookup_transform('map','body',rospy.Time(0),rospy.Duration(.2))
        except tf2_ros.TransformException:
            continue
        pose=tr.transform.translation
        if (tr.header.stamp < sent_at - rospy.Duration(.15) or
                (rospy.Time.now()-tr.header.stamp).to_sec()>.8 or
                math.dist([pose.x,pose.y,pose.z],best['seed'][:3])>.45):
            confirmed=0
            continue
        attempt=data.get('attempts')
        if attempt is None or attempt==last_attempt: continue
        last_attempt=attempt
        confirmed+=1
        if confirmed<2: continue
        import numpy as np
        from sensor_msgs.msg import PointCloud2
        import ground_filter
        from ground_scan_shadow import cloud_xyz, map_pose
        pending_csv = profile.runtime/'floor_survey.pending.csv'
        survey = np.loadtxt(pending_csv, delimiter=',', skiprows=1)
        if survey.ndim == 1:
            survey = survey[None, :]
        try:
            cmsg = rospy.wait_for_message('/base_link_cloud', PointCloud2, timeout=2.5)
            ctf = buf.lookup_transform('map', 'base_link', cmsg.header.stamp, rospy.Duration(.2))
            R_b, t_b = map_pose(ctf.transform)
            xyz_b = cloud_xyz(cmsg)
            pts_m = xyz_b @ R_b.T + t_b
            near_s = survey[np.hypot(survey[:,0]-t_b[0], survey[:,1]-t_b[1]) <= 1.0]
            if len(near_s) >= 6:
                z_ref = float(np.median(near_s[:,2]))
                rb = np.hypot(xyz_b[:,0], xyz_b[:,1])
                cand = pts_m[(rb >= .30) & (rb <= 2.5) & (pts_m[:,2] >= z_ref-.05) & (pts_m[:,2] <= z_ref+.10)]
                tiles = ground_filter._tile_samples(cand) if len(cand) >= 30 else np.empty((0,3))
                tiles = tiles[np.hypot(tiles[:,0]-t_b[0], tiles[:,1]-t_b[1]) <= 1.8]
                if len(tiles) >= 12 and np.percentile(tiles[:,2],85)-np.percentile(tiles[:,2],15) < .045:
                    design_b = np.column_stack((tiles[:,:2]-t_b[:2], np.ones(len(tiles))))
                    z_at_base = float(np.linalg.lstsq(design_b, tiles[:,2], rcond=None)[0][2])
                    dz = z_at_base - z_ref
                    if -.03 <= dz <= .09:
                        survey[:,2] += dz
                        np.savetxt(pending_csv, survey, delimiter=',', fmt='%.5f',
                                   header='level_x_m,level_y_m,level_z_m', comments='')
        except Exception:
            pass
        os.replace(str(pending_csv),str(profile.floor))
        rospy.set_param('/g1_operator/localized_map',profile.id)
        print('定位跟踪已建立',flush=True)
        break
else: raise SystemExit('定位未通过，请检查位置与朝向')
