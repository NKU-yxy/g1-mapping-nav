"""Pack console/pc2 for the robot. Same sources = same id on every computer."""
import gzip
import hashlib
import io
import tarfile
from pathlib import Path

SOURCE = Path(__file__).resolve().parent.parent/'pc2'
SUFFIXES = {'.py', '.sh', '.launch', '.yaml', '.html', '.js'}


def build(source=SOURCE):
    """Return (id, tgz bytes). The id hashes the uncompressed tar: gzip output varies by zlib."""
    raw = io.BytesIO()
    with tarfile.open(fileobj=raw, mode='w', format=tarfile.USTAR_FORMAT) as tar:
        for path in sorted(source.iterdir(), key=lambda p: p.name):
            if not path.is_file() or path.suffix not in SUFFIXES:
                continue
            data = path.read_bytes()
            if b'\r\n' in data:
                raise ValueError(f'{path.name} 是 Windows 换行，机器人上无法运行。请用 git 重新检出仓库')
            info = tarfile.TarInfo('./'+path.name)
            info.size = len(data)
            info.mode = 0o755 if path.suffix == '.sh' else 0o644
            tar.addfile(info, io.BytesIO(data))
    data = raw.getvalue()
    return hashlib.sha256(data).hexdigest(), gzip.compress(data, mtime=0)
