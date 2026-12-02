"""Convert a registered XYZ point cloud and ROS map to a portable console map."""
import hashlib
import json
import math
import os
import struct
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image
import yaml

PCD_TYPES = {('F', 4):'f4', ('F', 8):'f8',
             **{(kind, n):prefix+str(n) for kind,prefix in [('I','i'),('U','u')] for n in (1,2,4,8)}}
PLY_TYPES = dict(char='i1', int8='i1', uchar='u1', uint8='u1', short='i2', int16='i2',
                 ushort='u2', uint16='u2', int='i4', int32='i4', uint='u4', uint32='u4',
                 float='f4', float32='f4', double='f8', float64='f8')
MAX_BYTES = 1024**3
MAX_PIXELS = 32_000_000


def _header(stream):
    while stream.tell() < 65536:
        line = stream.readline(8192)
        if not line or not line.endswith(b'\n'):
            break
        yield line.decode('ascii').strip().split()
    raise ValueError('点云文件头缺失或过长')


def _lzf(data, expected):
    """PCL binary_compressed wraps an LZF stream of field-major data."""
    if expected > MAX_BYTES or expected > 90*len(data):
        raise ValueError('PCD 压缩数据长度不正确或超过 1 GiB')
    result = bytearray()
    pos = 0
    while pos < len(data):
        ctl = data[pos]
        pos += 1
        if ctl < 32:
            length = ctl+1
            if pos+length > len(data):
                raise ValueError('PCD 压缩数据截断')
            result.extend(data[pos:pos+length])
            pos += length
        else:
            length = ctl >> 5
            if length == 7:
                if pos >= len(data):
                    raise ValueError('PCD 压缩数据截断')
                length += data[pos]
                pos += 1
            if pos >= len(data):
                raise ValueError('PCD 压缩数据截断')
            distance = ((ctl & 31)<<8) + data[pos]+1
            pos += 1
            length += 2
            if distance > len(result):
                raise ValueError('PCD 压缩回溯位置无效')
            start = len(result)-distance
            pattern = result[start:start+min(length,distance)]
            result.extend((pattern*((length+len(pattern)-1)//len(pattern)))[:length])
        if len(result)>expected:
            raise ValueError('PCD 解压长度与文件头不符')
    if len(result)!=expected:
        raise ValueError('PCD 解压数据不完整')
    return result


def _pcd(f):
    h = {}
    for row in _header(f):
        if not row or row[0].startswith('#'):
            continue
        h[row[0].upper()] = row[1:]
        if row[0].upper() == 'DATA':
            break
    fields = h['FIELDS']
    sizes = list(map(int,h['SIZE']))
    counts = list(map(int,h.get('COUNT',['1']*len(fields))))
    types = h['TYPE']
    if not len(fields)==len(counts)==len(sizes)==len(types) or min(counts)<1 or min(sizes)<1:
        raise ValueError('PCD 字段布局不正确')
    width,height = int(h['WIDTH'][0]),int(h.get('HEIGHT',['1'])[0])
    n = int(h.get('POINTS',[width*height])[0])
    if width<=0 or height<=0 or n!=width*height:
        raise ValueError('PCD 点数与宽高不符')
    stride = sum(size*count for size,count in zip(sizes,counts))
    if stride*n > MAX_BYTES:
        raise ValueError('点云展开后超过 1 GiB')
    mode = h['DATA'][0].lower()
    indices = [fields.index(k) for k in ('x','y','z')]
    if any(counts[i]!=1 or fields.count(fields[i])!=1 for i in indices):
        raise ValueError('每个点必须各有一个 x、y、z 坐标')
    offsets = [sum(s*c for s,c in zip(sizes[:i],counts[:i])) for i in indices]
    if mode=='ascii':
        cols = [sum(counts[:i]) for i in indices]
        points = np.loadtxt(f, dtype='<f4', usecols=cols, ndmin=2)
        if len(points)!=n:
            raise ValueError('PCD 实际点数与文件头不符')
        return points
    if mode=='binary_compressed':
        packed,raw = struct.unpack('<II',f.read(8))
        if raw!=n*stride or packed != os.fstat(f.fileno()).st_size-f.tell():
            raise ValueError('PCD 压缩字节数与文件头不符')
        data = _lzf(f.read(packed),raw)
        offsets = [off*n for off in offsets]
        steps = [sizes[i] for i in indices]
    elif mode=='binary':
        if os.fstat(f.fileno()).st_size-f.tell()!=n*stride:
            raise ValueError('PCD 二进制字节数与点数不符')
        data=f.read()
        steps=[stride]*3
    else:
        raise ValueError('PCD 的 DATA 类型不受支持')
    points=np.empty((n,3),dtype='<f4')
    for axis,(i,off,step) in enumerate(zip(indices,offsets,steps)):
        points[:,axis]=np.ndarray((n,),dtype='<'+PCD_TYPES[types[i].upper(),sizes[i]],
                                  buffer=data,offset=off,strides=(step,))
    return points


def _ply(f):
    if f.readline().strip()!=b'ply':
        raise ValueError('PLY 文件标识不正确')
    elements=[]
    fmt=None
    for row in _header(f):
        if not row:continue
        if row[0]=='format':fmt=row[1]
        elif row[0]=='element':elements.append((row[1],int(row[2]),[]))
        elif row[0]=='property':elements[-1][2].append(row[1:])
        elif row[0]=='end_header':break
    if fmt not in ('ascii','binary_little_endian','binary_big_endian'):
        raise ValueError('PLY 编码不受支持')
    for name,n,props in elements:
        if n<0 or n>MAX_BYTES//4:
            raise ValueError('PLY 元素数无效')
        if name!='vertex' and fmt=='ascii':
            for _ in range(n):
                if not f.readline():raise ValueError('PLY 数据截断')
            continue
        if any(len(prop)!=2 for prop in props):
            raise ValueError('PLY 顶点之前及顶点本身须为标量属性，支持后置网格面')
        prefix='>' if fmt=='binary_big_endian' else '<'
        dtype=np.dtype([(key,prefix+PLY_TYPES[typ]) for typ,key in props])
        if name!='vertex':
            f.seek(n*dtype.itemsize,1)
            continue
        cols=[list(dtype.names).index(k) for k in ('x','y','z')]
        if not n or n*max(12,dtype.itemsize)>MAX_BYTES:
            raise ValueError('PLY 顶点数据为空或过大')
        if fmt=='ascii':
            pts=np.loadtxt(f,usecols=cols,max_rows=n,ndmin=2,dtype='<f4')
        else:
            raw=np.fromfile(f,dtype,count=n)
            pts=np.column_stack([raw[k] for k in ('x','y','z')]).astype('<f4',copy=False)
        if len(pts)!=n:raise ValueError('PLY 顶点数据截断')
        return pts
    raise ValueError('PLY 缺少 vertex 元素')


def _grid(yaml_file,image_file):
    if yaml_file.stat().st_size>1024**2:
        raise ValueError('栅格 YAML 文件过大')
    h=yaml.safe_load(yaml_file.read_text(encoding='utf-8-sig'))
    if not isinstance(h,dict) or not isinstance(h.get('image'),str):
        raise ValueError('栅格 YAML 缺少 image')
    expected=h['image'].replace(chr(92),'/').rsplit('/',1)[-1]
    if expected.casefold()!=image_file.name.casefold():
        raise ValueError('栅格 YAML 指定的图像是 '+expected+'，请选择同名原图')
    origin=h.get('origin')
    if not isinstance(origin,list) or len(origin)!=3:
        raise ValueError('栅格 origin 应为 [x, y, yaw]')
    origin=[float(v) for v in origin]
    res=float(h['resolution'])
    mode=h.get('mode','trinary')
    neg=h.get('negate',0)
    free,occ=float(h.get('free_thresh',.196)),float(h.get('occupied_thresh',.65))
    if (not np.isfinite([*origin,res]).all() or res<=0 or not 0<=free<occ<=1
            or mode not in ('trinary','scale','raw') or neg not in (0,1)):
        raise ValueError('栅格 YAML 的分辨率、原点、阈值或 mode 无效')
    with Image.open(image_file) as im:
        if im.format not in ('PNG','PPM') or im.width*im.height>MAX_PIXELS:
            raise ValueError('请选择 PGM 或 PNG 栅格，最多 3200 万像素')
        if im.mode in ('I','F') or im.mode.startswith('I;'):
            raise ValueError('栅格须为 8 位灰度或 8 位/通道彩色图')
        has_alpha='A' in im.mode or 'transparency' in im.info
        image=im.convert('RGBA' if has_alpha else ('L' if im.mode in ('L','1') else 'RGB'))
    pix=np.asarray(image)
    channels=pix if mode=='trinary' or not has_alpha else pix[:,:,:3]
    avg=np.mean(channels,axis=2,dtype=np.float64) if pix.ndim==3 else pix.astype(float)
    if neg:avg=255.-avg
    if mode=='raw':
        cells=avg.astype('i2')
        cells[cells>100]=-1
    else:
        prob=(255.-avg)/255.
        cells=np.full(prob.shape,-1,dtype='i2')
        if mode=='scale':
            between=(prob>=free)&(prob<=occ)
            if has_alpha:between &= pix[:,:,3]>0
            cells[between]=(99*(prob[between]-free)/(occ-free)).astype('i2')
        cells[prob>occ]=100
        cells[prob<free]=0
    config=dict(image='occupancy.png',mode=mode,resolution=res,origin=origin,
                negate=int(neg),occupied_thresh=occ,free_thresh=free)
    return config,image,cells

def _axis_aligned(config,cells,out):
    """Conservatively rasterize rotated cells for ROS1's axis-aligned StaticLayer."""
    ox,oy,yaw=config['origin']
    yaw=math.remainder(yaw,2*math.pi)
    if abs(yaw)<1.e-12:
        return dict(config,origin=[ox,oy,0.])
    c,s=math.cos(yaw),math.sin(yaw)
    res=config['resolution']
    h,w=cells.shape
    # Work in grid-cell units, with Y increasing upward.
    corners=np.array([[0,0],[w*c,w*s],[-h*s,h*c],[w*c-h*s,w*s+h*c]])
    lower=np.floor(corners.min(axis=0)+1.e-9)
    upper=np.ceil(corners.max(axis=0)-1.e-9)
    width,height=(upper-lower).astype(int)
    if width*height>MAX_PIXELS or width<1 or height<1:
        raise ValueError('转正后的导航栅格尺寸超限或无效')
    nav=np.empty((height,width),dtype='uint8')
    halfspan=.5*(1+abs(c)+abs(s))-1.e-10
    xs=lower[0]+np.arange(width)+.5
    for start in range(0,height,max(1,65536//width)):
        end=min(height,start+max(1,65536//width))
        ys=lower[1]+np.arange(start,end)[:,None]+.5
        u,v=c*xs+s*ys,-s*xs+c*ys
        ix,iy=np.floor(u).astype(int),np.floor(v).astype(int)
        worst=np.zeros(u.shape,dtype='uint8')
        unknown=np.zeros(u.shape,dtype=bool)
        for dy in (-1,0,1):
            for dx in (-1,0,1):
                cx,cy=ix+dx,iy+dy
                du,dv=u-(cx+.5),v-(cy+.5)
                # Separating-axis test over source and destination cell axes.
                hit=(abs(du)<halfspan)&(abs(dv)<halfspan)&(abs(c*du-s*dv)<halfspan)&(abs(s*du+c*dv)<halfspan)
                inside=(cx>=0)&(cx<w)&(cy>=0)&(cy<h)
                unknown |= hit & ~inside
                sel=hit&inside
                values=cells[h-1-cy[sel],cx[sel]]
                unknown[sel] |= values<0
                worst[sel]=np.maximum(worst[sel],np.maximum(values,0))
        worst[unknown&(worst<100)]=255
        nav[height-end:height-start]=worst[::-1]
    Image.fromarray(nav).save(out/'nav_occupancy.png')
    return dict(config,image='nav_occupancy.png',mode='raw',negate=0,
                origin=[float(ox+lower[0]*res),float(oy+lower[1]*res),0.])


def _sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest() if hasattr(hashlib,'file_digest') else _stream_hash(stream)


def _stream_hash(stream):
    h=hashlib.sha256()
    for chunk in iter(lambda:stream.read(1024**2),b''):h.update(chunk)
    return h.hexdigest()


def import_map(cloud_path,yaml_path,image_path,output_dir,name=None):
    """Convert supplied files without consulting paths embedded in the uploaded YAML."""
    cloud_path,yaml_path,image_path,out=map(Path,(cloud_path,yaml_path,image_path,output_dir))
    if out.exists() and (not out.is_dir() or any(out.iterdir())):
        raise ValueError('地图输出目录须为空')
    out.parent.mkdir(parents=True,exist_ok=True)
    if cloud_path.stat().st_size>MAX_BYTES:
        raise ValueError('点云文件超过 1 GiB')
    try:
        cfg,image,cells=_grid(yaml_path,image_path)
        with cloud_path.open('rb') as f:
            suffix=cloud_path.suffix.lower()
            if suffix=='.pcd':pts=_pcd(f)
            elif suffix=='.ply':pts=_ply(f)
            else:raise ValueError('点云须为 PCD 或 PLY 文件')
    except (KeyError,IndexError,UnicodeError,TypeError,OverflowError,struct.error,yaml.YAMLError) as exc:
        raise ValueError('地图文件结构异常：'+str(exc)) from exc
    finite=np.isfinite(pts).all(axis=1)
    if not finite.all():pts=pts[finite]
    if not len(pts):raise ValueError('点云没有有效的 XYZ 坐标')
    bounds=np.array([pts.min(axis=0),pts.max(axis=0)],dtype=float)
    cfgmap={'origin':cfg['origin'],'resolution':cfg['resolution'],'width':image.width,'height':image.height}
    # Reject coordinate frames with no cloud return anywhere over the grid.
    ox,oy,yaw=cfg['origin'];c,s=math.cos(yaw),math.sin(yaw)
    overlaps=False
    for k in range(0,len(pts),100000):
        x,y=pts[k:k+100000,:2].astype(float).T
        u=(x-ox)*c+(y-oy)*s
        v=-(x-ox)*s+(y-oy)*c
        if np.any((0<=u)&(u<image.width*cfg['resolution'])&(0<=v)&(v<image.height*cfg['resolution'])):
            overlaps=True
            break
    if not overlaps:
        raise ValueError('点云与栅格的地图坐标范围没有重合，请核实坐标系和米制单位')
    title=cloud_path.stem if name is None or not str(name).strip() else str(name).strip()
    if len(title)>160:raise ValueError('地图名最多 160 个字符')
    sampled=pts[::max(1,math.ceil(len(pts)/500000))]
    span=max(float(np.max(bounds[1]-bounds[0])),1.)
    tile=max(.04,span/1600)
    voxels=np.floor((sampled.astype(float)-bounds[0])/tile).astype(np.int64)
    idx=np.unique(voxels,axis=0,return_index=True)[1]
    preview=np.asarray(sampled[idx[::max(1,math.ceil(len(idx)/60000))]],dtype='<f4')
    with tempfile.TemporaryDirectory(prefix='.convert-',dir=out.parent) as tmp:
        stage=Path(tmp)/'map'
        stage.mkdir()
        with (stage/'map.pcd').open('wb') as f:
            header=('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                    f'WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n')
            f.write(header.encode('ascii'))
            pts.astype('<f4',copy=False).tofile(f)
        preview.tofile(stage/'map3d.bin')
        image.save(stage/'occupancy.png')
        # Preserve visual orientation: input row 0 is the top of the map.
        gray=np.where(cells<0,205,np.rint(255*(1-cells.astype(float)/100))).astype('u1')
        Image.fromarray(gray).save(stage/'map.png')
        nav=_axis_aligned(cfg,cells,stage)
        for stem,config in [('occupancy',cfg),('nav_occupancy',nav)]:
            (stage/(stem+'.yaml')).write_text(yaml.safe_dump(config,sort_keys=False),encoding='utf-8')
        meta=dict(name=title,**cfgmap,bounds=bounds.tolist(),points=len(pts),
                  dropped_nonfinite=int(len(finite)-len(pts)),preview_points=len(preview),
                  preview_format='f32_xyz_m',nav_origin=nav['origin'],
                  sha256={p.name:_sha(p) for p in sorted(stage.iterdir())})
        (stage/'map.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
        if out.exists():out.rmdir()
        stage.rename(out)
    return meta
