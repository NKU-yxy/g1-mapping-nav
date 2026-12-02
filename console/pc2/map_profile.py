"""Map-scoped localization assets for the operator console."""
import json
import math
import os
import re
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


class MapProfile:
    def __init__(self, map_id=None):
        self.id = map_id or os.environ.get('G1_MAP_ID', '')
        maps = Path.home() / 'wk_maps'
        if not re.fullmatch('[0-9a-f]{64}', self.id):
            raise ValueError('地图标识无效')
        self.directory = maps / 'operator_maps' / self.id
        self.runtime = Path(__file__).resolve().parent / 'map-runs' / self.id
        self.cloud = self.directory / 'map.pcd'
        self.floor = self.runtime / 'floor_survey.csv'
        self.meta = json.loads((self.directory / 'map.json').read_text())


def read_xyz(path):
    with path.open('rb') as f:
        header = {}
        for _ in range(64):
            line = f.readline(4096)
            if not line:
                break
            words = line.decode('ascii').split()
            if words:
                header[words[0].upper()] = words[1:]
            if words[:1] == ['DATA']:
                break
        if (header.get('FIELDS') != ['x','y','z'] or header.get('DATA') != ['binary'] or
                header.get('SIZE') != ['4']*3 or header.get('TYPE') != ['F']*3 or
                header.get('COUNT', ['1']*3) != ['1']*3):
            raise ValueError('定位点云必须为已转换的二进制 XYZ PCD')
        n = int(header['POINTS'][0])
        if n < 1 or path.stat().st_size-f.tell() != n*12:
            raise ValueError('定位点云长度不符')
        return np.fromfile(f, dtype='<f4', count=3*n).reshape(-1,3)


def grid_coordinates(points, info):
    q = info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    c, s = math.cos(yaw), math.sin(yaw)
    xy = np.asarray(points) - (info.origin.position.x, info.origin.position.y)
    return xy @ np.array([[c,-s],[s,c]])


def grid_free(points, grid):
    cells = np.floor(grid_coordinates(points,grid.info) / grid.info.resolution).astype(np.int64)
    w,h = grid.info.width,grid.info.height
    x,y = cells.T
    inside = (x>=0)&(x<w)&(y>=0)&(y<h)
    free = np.zeros(len(x),dtype=bool)
    free[inside] = np.asarray(grid.data,dtype=np.int8).reshape(h,w)[y[inside],x[inside]] == 0
    return free


def floor_reference(xyz, grid, start_xy, measured_z=None):
    """Use occupied-height evidence from free map cells connected to the starting floor."""
    if not grid_free([start_xy],grid)[0]:
        raise ValueError('起始位置在占据或未知栅格中')
    xyz = xyz[grid_free(xyz[:,:2],grid) & np.isfinite(xyz).all(axis=1)]
    if not len(xyz):
        raise ValueError('这张地图没有空闲区域的地面点')
    # A compact lower surface per tile; reject single low outliers.
    tiles = np.floor(xyz[:,:2]/.35).astype(np.int64)
    order = np.lexsort((xyz[:,2],tiles[:,1],tiles[:,0]))
    p,key = xyz[order],tiles[order]
    starts = np.r_[0,np.flatnonzero(np.any(np.diff(key,axis=0),axis=1))+1]
    counts = np.diff(np.r_[starts,len(p)])
    low = starts+((counts-1)*.08).astype(int)
    third = np.minimum(low+2, starts+counts-1)
    tight = (counts>=4)&(p[third,2]-p[low,2]<.025)
    samples = p[low[tight]+1]
    if len(samples)<6:
        raise ValueError('地图中成片的地面点不足，导入的点云需保留地面')
    tree = cKDTree(samples[:,:2])
    near = np.array(tree.query_ball_point(start_xy,1.0),dtype=int)
    if len(near)<6 or tree.query(start_xy)[0]>.5:
        raise ValueError('起点附近缺少可验证的地面点，请在已建图空闲区定位')
    heights = samples[near,2]
    z = float(np.median(heights)) if measured_z is None else float(measured_z)
    if (not np.isfinite(z) or (measured_z is None and np.ptp(np.percentile(heights,[10,90]))>.12)):
        raise ValueError('起点周围存在多个高度，请指定脚下地面的地图 Z 坐标')
    seed = near[np.abs(heights-z)<.055]
    if len(seed)<6:
        raise ValueError('起点地面高度与该图的点云不符')
    pairs = tree.query_pairs(.58,output_type='ndarray')
    linked = pairs[np.abs(samples[pairs[:,0],2]-samples[pairs[:,1],2])<=.042]
    graph = coo_matrix((np.ones(len(linked)),(linked[:,0],linked[:,1])),shape=(len(samples),len(samples)))
    _,labels = connected_components(graph,directed=False)
    ids, votes = np.unique(labels[seed],return_counts=True)
    winner = np.argmax(votes)
    if votes[winner]<6 or votes[winner]<.8*len(seed):
        raise ValueError('起点附近没有连续的单层地面')
    return samples[labels==ids[winner]], float(np.median(samples[seed[labels[seed]==ids[winner]],2]))


def verify_grid(profile, grid):
    """Refuse goals when ROS is serving a different map than the desktop preview."""
    import yaml
    data = yaml.safe_load((profile.directory/'nav_occupancy.yaml').read_text())
    import cv2
    image = cv2.imread(str(profile.directory/data['image']),cv2.IMREAD_UNCHANGED)
    info = grid.info
    if (image is None or image.shape[:2] != (info.height,info.width)
            or abs(info.resolution-data['resolution'])>1e-6
            or math.dist((info.origin.position.x,info.origin.position.y),data['origin'][:2])>1e-5
            or abs(info.origin.orientation.z)>1e-6 or abs(data['origin'][2])>1e-6
            or grid._connection_header.get('callerid') != '/map_server'
            or grid.header.frame_id.lstrip('/') != 'map'):
        raise ValueError('ROS 栅格与选中的地图不一致，请关闭旧地图节点后重新连接')
    if data.get('mode','trinary') == 'trinary' and image.ndim==2 and image.dtype==np.uint8:
        intensity = image[::-1].astype(float) / 255
        prob = intensity if data['negate'] else 1-intensity
        expected = np.where(prob>data['occupied_thresh'],100,np.where(prob<data['free_thresh'],0,-1))
        if not np.array_equal(expected.ravel(),grid.data):
            raise ValueError('ROS 占据栅格的内容与所选地图不一致')


def initial_seed(profile, points, grid, coords):
    if not coords:
        raise ValueError('请选择该地图上的机器人位置和朝向')
    if len(coords) not in (3,4):
        raise ValueError('定位需要地图 X、Y、朝向（弧度），可附地面 Z')
    numbers = [float(value) for value in coords]
    if not all(map(math.isfinite,numbers)):
        raise ValueError('定位坐标或朝向无效')
    x,y,yaw = numbers[:3]
    floor,z = floor_reference(points,grid,(x,y),numbers[3] if len(numbers)==4 else None)
    # The UI supplies world-frame yaw. The fixed base_link/body rotation is about X.
    return [x,y,z+1.30,math.pi,0.,yaw], floor
