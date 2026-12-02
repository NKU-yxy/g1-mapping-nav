import sys

import numpy as np, json, rospy
from nav_msgs.msg import OccupancyGrid
from map_profile import MapProfile, initial_seed, read_xyz
profile = MapProfile()
profile.runtime.mkdir(parents=True,exist_ok=True)

from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import read_points
rospy.init_node('static_origin_cloud_fit',anonymous=True)
def capture():
 try: m=rospy.wait_for_message('/body_cloud',PointCloud2,timeout=5)
 except rospy.ROSException as exc:
  raise SystemExit('未收到雷达实时点云（/body_cloud 超时），请检查雷达连接或是否有其他导航进程占用雷达') from exc
 assert m.header.frame_id.strip('/')=='body', m.header.frame_id
 return np.array(list(read_points(m,field_names=('x','y','z'),skip_nans=True)))
def vox(p,s):
 return p[np.unique(np.floor(p/s).astype(int),axis=0,return_index=True)[1]]
def structural(p):
 return p[(np.linalg.norm(p,axis=1)>.8)&(np.linalg.norm(p,axis=1)<14)]
p=vox(structural(np.vstack([capture() for _ in range(3)])),.14)
val=vox(structural(capture()),.17)
if len(p)<30 or len(val)<30: raise SystemExit('实时定位点云不足')
mappts=read_xyz(profile.cloud)
explicit = bool(sys.argv[1:])
if explicit:
 try: grid = rospy.wait_for_message('/map_2d',OccupancyGrid,timeout=5)
 except rospy.ROSException as exc:
  raise SystemExit('未收到二维地图数据（/map_2d 超时），请重新连接机器人预览') from exc
else:
 grid = None
s,floor = initial_seed(profile,mappts,grid,sys.argv[1:])
mappts=vox(mappts[np.linalg.norm(mappts[:,:2]-s[:2],axis=1)<18],.07)
if len(mappts)<30: raise SystemExit('选定位置附近的地图点不足')
tree=cKDTree(mappts)
def score(q):
 return np.minimum(tree.query(q)[0],.50).mean()
starts=[]
sparse=p[::max(1,len(p)//350)]
for yaw in np.arange(-70,71,5):
 orientation=Rotation.from_euler('xyz',[s[3],s[4],s[5]+np.deg2rad(yaw)])
 R=orientation.as_matrix() if hasattr(orientation,'as_matrix') else orientation.as_dcm()
 a=sparse@R.T
 for x in [-.65,0,.65]:
  for y in [-.55,0,.55]:
   t=np.array(s[:3])+[x,y,0]
   starts.append((score(a+t),R,t))
sol=[]
from_matrix = getattr(Rotation,'from_matrix',None) or Rotation.from_dcm
for loss,R,t in sorted(starts,key=lambda v:v[0])[:6]:
 for limit in [.65,.40,.25]:
  for j in range(16):
   a=p@R.T+t
   ds,idx=tree.query(a)
   mask=ds<min(limit,np.quantile(ds,.83))
   if np.count_nonzero(mask)<6: break
   src=a[mask]; dst=mappts[idx[mask]]
   u,_,v=np.linalg.svd((src-src.mean(0)).T@(dst-dst.mean(0)))
   mat=v.T@u.T
   if np.linalg.det(mat)<0: v[-1]*=-1; mat=v.T@u.T
   dt=dst.mean(0)-mat@src.mean(0)
   R=mat@R; t=mat@t+dt
   if np.linalg.norm(dt)<.001 and np.linalg.norm(from_matrix(mat).as_rotvec())<.0005: break
 ds=tree.query(val@R.T+t)[0]
 sol.append(dict(seed=t.tolist()+from_matrix(R).as_euler('xyz').tolist(),cost=float(np.minimum(ds,.5).mean()),inliers=float(np.mean(ds<.15)),median=float(np.median(ds))))
sol.sort(key=lambda z:z['cost'])
if explicit:
 # A repeated office bay can match well despite being far from the selected pose.
 if np.linalg.norm(np.asarray(sol[0]['seed'][:2])-s[:2])>1.0 or abs(sol[0]['seed'][2]-s[2])>.45:
  raise SystemExit('配准位置与点选起点偏差过大')
np.savetxt(profile.runtime/'floor_survey.pending.csv',floor,delimiter=',',fmt='%.5f',
           header='level_x_m,level_y_m,level_z_m',comments='')
sol[0]['explicit_seed'] = explicit
with (profile.runtime/'live_origin_fit.json').open('w') as f:
 json.dump(sol,f)
print(json.dumps(sol[::max(1,len(sol)-1)]),flush=True)

