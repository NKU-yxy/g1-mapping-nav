"""Regenerate bundled_maps/: an invented 12 x 8 m floor, not a real place."""
from pathlib import Path
import shutil
import tempfile

import numpy as np
from PIL import Image

from map_library import MapLibrary

ROOT = Path(__file__).resolve().parent
RES, WIDTH, HEIGHT = .05, 240, 160
# x0, y0, x1, y1, height (metres)
WALLS = [(0,0,12,.15,2.4), (0,7.85,12,8,2.4), (0,0,.15,8,2.4), (11.85,0,12,8,2.4),
         (7,0,7.15,3.2,2.4), (7,4.6,7.15,8,2.4), (2,5,3.6,6,.75), (9,1.2,10.6,2,.9), (4.4,2,5,2.6,1.1)]


def build(library):
    rng = np.random.default_rng(1)
    grid = np.full((HEIGHT, WIDTH), 254, 'uint8')
    points = []
    for x0,y0,x1,y1,h in WALLS:
        grid[round(y0/RES):round(y1/RES), round(x0/RES):round(x1/RES)] = 0
        n = int(180*h*(x1-x0+y1-y0))
        side = rng.integers(4, size=n)
        u = rng.random(n)
        x = np.where(side<2, x0+u*(x1-x0), np.where(side==2, x0, x1))
        y = np.where(side>1, y0+u*(y1-y0), np.where(side==0, y0, y1))
        points.append(np.c_[x, y, rng.random(n)*h])
    floor = rng.random((4500,2))*[12,8]
    free = grid[(floor[:,1]/RES).astype(int), (floor[:,0]/RES).astype(int)] == 254
    points.append(np.c_[floor[free], rng.normal(0, .004, free.sum())])
    cloud = np.vstack(points).astype('<f4')
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        header = ('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                  f'WIDTH {len(cloud)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(cloud)}\nDATA binary\n')
        (tmp/'sample.pcd').write_bytes(header.encode()+cloud.tobytes())
        Image.fromarray(grid[::-1]).save(tmp/'sample.pgm')
        (tmp/'sample.yaml').write_text('image: sample.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n'
                                       'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
        return library.add(dict(cloud=tmp/'sample.pcd', yaml=tmp/'sample.yaml', image=tmp/'sample.pgm',
                                name='示例地图（虚构）'))['id']


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        library = MapLibrary(Path(tmp), Path(tmp)/'storage')
        ident = build(library)
        shutil.rmtree(ROOT/'bundled_maps', ignore_errors=True)
        shutil.copytree(library.directory(ident), ROOT/'bundled_maps'/ident)
        print(ident)
