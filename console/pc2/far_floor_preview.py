"""Extend preview ground support using recent stationary measurements in the same map."""
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import ground_filter as gf

class FarFloor:
    def __init__(self):
        self.clear()

    def clear(self):
        self.frames = deque(maxlen=9)
        self.origin = None

    def update(self, xyz, rotation, translation, stamp, result):
        heading = rotation[:, 0]
        if (self.origin is None or not self.frames or
                not 0 < stamp-self.frames[-1][0] < .35 or
                np.linalg.norm(translation-self.origin) > .08 or
                np.dot(heading,self.heading) < .999):
            self.clear()
            self.origin, self.heading = translation.copy(), heading.copy()
        world = xyz @ rotation.T + translation
        height = world[:,2] - (world[:,:2] @ result.floor_coeff[:2] + result.floor_coeff[2])
        # Keep the 7 m near-field fit as the independent height anchor.
        scope = (xyz[:,0] >= 4.) & (xyz[:,0] <= 12.) & (np.abs(xyz[:,1]) < 2.)
        seeds = world[scope & (np.abs(height) < .08)]
        self.frames.append((stamp, seeds))
        if len(self.frames) < 4 or self.frames[-1][0]-self.frames[0][0] > 1.1:
            return
        points = np.concatenate([p for _,p in self.frames])
        if len(points) < 90:
            return
        # A tile needs agreeing returns in three distinct frames. Its median
        # residual is relative to the current near-field plane, in map metres.
        cells = np.floor(points[:,:2]/gf.TILE).astype(np.int32)
        _, tile = np.unique(cells,axis=0,return_inverse=True)
        frame_idx = np.repeat(np.arange(len(self.frames)),[len(p) for _,p in self.frames])
        observations = np.unique(tile*len(self.frames)+frame_idx)//len(self.frames)
        repeat = np.bincount(observations,minlength=tile.max()+1)
        residual = points[:,2]-(points[:,:2]@result.floor_coeff[:2]+result.floor_coeff[2])
        order = np.lexsort((residual,tile))
        count = np.bincount(tile)
        first = np.cumsum(count)-count
        def quantile(frac):
            return order[first+((count-1)*frac).astype(int)]
        med = quantile(.5)
        tight = residual[quantile(.90)]-residual[quantile(.10)] < .018
        good = (repeat>=3)&(count>=6)&tight&(np.abs(residual[med])<.026)
        centers = points[med[good],:2]
        dz = residual[med[good]]
        if len(centers)<6:
            return
        # Extend only over short, smooth links connected back to current
        # independently supported floor. Disconnected low platforms stay obstacles.
        near = result.support.query(centers,k=3)[0]
        anchors = (near[:,0]<.30)&(near[:,2]<.55)&(np.abs(dz)<.009)
        if not anchors.any():
            return
        edges = cKDTree(centers).query_pairs(.51,output_type='ndarray')
        edges = edges[np.abs(dz[edges[:,0]]-dz[edges[:,1]])<.010]
        graph = coo_matrix((np.ones(len(edges)),(edges[:,0],edges[:,1])),shape=(len(dz),len(dz)))
        _, labels = connected_components(graph,directed=False)
        supported = np.isin(labels,labels[anchors])
        if supported.sum()<3:
            return
        tree = cKDTree(centers[supported])
        candidates = np.flatnonzero(scope & (np.abs(height)<.028) & ~result.ground_mask)
        if not len(candidates):
            return
        distances, idx = tree.query(world[candidates,:2],k=3)
        local = dz[supported][idx]
        witnessed = ((distances[:,0]<.30)&(distances[:,2]<.56)&(np.ptp(local,axis=1)<.013)
                     &(np.abs(height[candidates]-np.median(local,axis=1))<.012))
        ground = candidates[witnessed]
        result.ground_mask[ground] = True
        result.obstacle_mask[ground] = False
