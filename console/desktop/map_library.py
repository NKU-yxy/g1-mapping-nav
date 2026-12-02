"""Local map library, atomic imports and bounded multipart uploads."""
import hashlib
import json
import mmap
import os
from email.message import Message
from email.parser import BytesHeaderParser
from pathlib import Path
import re
import tempfile


MAP_ID = re.compile(r'[a-f0-9]{64}')
RESERVED = re.compile(r'(con|prn|aux|nul|com\d|lpt\d)(\..*)?',re.I)   # unusable names on Windows
MAX_UPLOAD = 512 * 1024 * 1024


def upload_parts(stream, size, content_type, folder):
    header = Message()
    header['Content-Type'] = content_type
    boundary = header.get_boundary()
    if header.get_content_type() != 'multipart/form-data' or not boundary or not re.fullmatch(r'[A-Za-z0-9()+_.,:=?/-]{1,70}', boundary):
        raise ValueError('上传表单格式错误')
    if not 0 < size <= MAX_UPLOAD:
        raise ValueError('一张地图的上传总大小须在 512 MiB 以内')
    marker = b'--' + boundary.encode('ascii')
    with tempfile.TemporaryFile(dir=folder) as body:
        remaining = size
        while remaining:
            chunk = stream.read(min(1 << 20, remaining))
            if not chunk:
                raise ValueError('上传中断')
            body.write(chunk)
            remaining -= len(chunk)
        body.flush()
        with mmap.mmap(body.fileno(), 0, access=mmap.ACCESS_READ) as data:
            pos = 0
            parts = {}
            while data[pos:pos+len(marker)] == marker:
                pos += len(marker)
                if data[pos:pos+2] == b'--':
                    if not {'cloud','yaml','image'} <= parts.keys():
                        raise ValueError('请选择点云、栅格 YAML 和栅格图片')
                    return parts
                if data[pos:pos+2] != b'\r\n':
                    break
                end = data.find(b'\r\n\r\n',pos+2,pos+16384)
                if end < 0:
                    break
                h = BytesHeaderParser().parsebytes(data[pos+2:end])
                key = h.get_param('name', header='content-disposition')
                if key not in ('cloud','yaml','image','name') or key in parts:
                    raise ValueError('地图表单字段无效')
                start = end+4
                end = data.find(b'\r\n'+marker,start)
                while end >= 0 and data[end+len(marker)+2:end+len(marker)+4] not in (b'--',b'\r\n'):
                    end = data.find(b'\r\n'+marker,end+2)
                if end < 0: break
                if key == 'name':
                    if end-start>512: raise ValueError('地图名称太长')
                    parts[key]=data[start:end].decode('utf-8').strip()
                else:
                    raw_headers = data[pos+2:start-4].decode('utf-8')
                    # Browsers send multipart filenames as UTF-8, including Chinese.
                    from email.parser import Parser
                    filename=Parser().parsestr(raw_headers).get_filename() or ''
                    if not filename or Path(filename).name!=filename or re.search(r'[<>:"/\\|?*\x00-\x1f]',filename) or filename.rstrip(' .')!=filename or RESERVED.fullmatch(filename):
                        raise ValueError('地图文件名无效')
                    dest=folder/key/filename
                    dest.parent.mkdir()
                    with dest.open('xb') as out:
                        for i in range(start,end,1 << 20):
                            out.write(data[i:min(i+(1 << 20),end)])
                    parts[key]=dest
                pos=end+2
    raise ValueError('地图表单未完整接收')


class MapLibrary:
    def __init__(self, root, storage):
        self.bundled = root/'bundled_maps'
        self.storage = storage
        self.maps = storage/'maps'
        self.maps.mkdir(parents=True,exist_ok=True)
        self.selection = storage/'active.json'

    def directory(self, ident):
        if not isinstance(ident,str) or not MAP_ID.fullmatch(ident):
            raise ValueError('地图编号无效')
        for base in (self.maps,self.bundled):
            path=base/ident
            if (path/'map.json').is_file(): return path
        raise ValueError('所选地图不存在')

    def metadata(self, ident):
        info=json.loads((self.directory(ident)/'map.json').read_text(encoding='utf-8'))
        ox,oy,yaw=info['origin']
        return dict(info,id=ident,bundled=self.is_bundled(ident),grid=[ox,oy,info['resolution'],info['width'],info['height'],yaw])

    def listing(self):
        ids={p.name for base in (self.maps,self.bundled) if base.is_dir()
             for p in base.iterdir() if MAP_ID.fullmatch(p.name) and (p/'map.json').is_file()}
        return sorted((self.metadata(i) for i in ids),key=lambda m:m['name'])

    def active(self):
        if self.selection.exists():
            ident=json.loads(self.selection.read_text(encoding='utf-8'))['id']
            try:
                self.metadata(ident)
                return ident
            except ValueError: pass      # selected map was deleted, or comes from an older version
        maps=self.listing()
        if not maps: raise ValueError('地图库是空的，缺少 bundled_maps 自带地图')
        return next((m['id'] for m in maps if m['bundled']),maps[0]['id'])

    def is_bundled(self, ident):
        return self.directory(ident).parent==self.bundled

    def select(self, ident):
        self.metadata(ident)
        with tempfile.NamedTemporaryFile(dir=self.storage,delete=False) as f:
            f.write(json.dumps({'id':ident}).encode()); stage=f.name
        os.replace(stage,self.selection)

    def add(self, files):
        from map_import import import_map
        with tempfile.TemporaryDirectory(dir=self.maps) as tmp:
            result=Path(tmp)/'result'
            import_map(files['cloud'],files['yaml'],files['image'],result,name=files.get('name') or files['cloud'].stem)
            digest=hashlib.sha256()
            for p in sorted(result.iterdir()):
                with p.open('rb') as src:
                    digest.update(p.name.encode()+b'\0'+hashlib.sha256(src.read()).digest())
            ident=digest.hexdigest()
            if not (self.bundled/ident/'map.json').is_file() and not (self.maps/ident/'map.json').is_file():
                try: result.rename(self.maps/ident)
                except OSError:      # Windows: exists; macOS/Linux: directory not empty
                    if not (self.maps/ident/'map.json').is_file(): raise
        return self.metadata(ident)
