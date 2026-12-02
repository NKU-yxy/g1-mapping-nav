"""What counts as an obstacle, by height above the floor. Pure numpy, no ROS. Python 3.8.

Why: the 2D /scan used to be every return between -1.0 m and +0.15 m around the lidar IN THE
BODY FRAME. That lower edge is only ~0.17 m above the floor, so as soon as the torso leans
forward (6 deg is common while walking) the floor 1.5 m ahead is inside the band, and with it
cables and floor patterns. Here every point is levelled with the localization first.

Height above the floor (metres):
  < low_m (0.10)            ignored: floor, cables, thresholds
  low_m .. tall_m (0.30)    obstacle only if it has some volume: a group of points at least
                            min_size_m (0.15) long and wide, or a wide upright face
  tall_m .. top_m (1.40)    always an obstacle (people, chairs, walls)
A cell must be seen in 2 of the last 3 frames (0.2-0.3 s) before it counts. "The same" cell
may be 2-4 cells away, depending on the time between the frames: a person walks on meanwhile.

The inverted MID-360 looks down at most ~52 deg, so anything lower than ~0.5 m disappears
from view within about a metre of the robot. Such low cells, once seen standing still, are
remembered until the floor is seen again in their place, or for memory_s (15 s) during which
they were far enough away (memory_hold_m) to be seen. Closer than that they stay: not seeing
a box there does not mean that it is gone. forget() clears them by hand.

A cloud with fewer than min_cloud_points is refused (ValueError): "no data" must never look
like "nothing there".

NOT covered: drops, downward stairs and steps lower than low_m. Paint those occupied in the map.
"""
from collections import deque

import numpy as np

ANGLE_MIN, ANGLE_MAX, ANGLE_INCREMENT = -3.1415926, 3.1415926, 0.007
RANGE_MIN, RANGE_MAX = 0.2, 100.0
BEAMS = int(np.ceil((ANGLE_MAX - ANGLE_MIN) / ANGLE_INCREMENT))


class FilterParams(object):
    def __init__(self, **kw):
        self.low_m = 0.10
        self.tall_m = 0.30
        self.top_m = 1.40            # the G1 is 1.32 m tall
        self.max_range_m = 6.0
        self.cell_m = 0.10
        self.min_points = 3          # returns in a cell and its neighbours over 3 frames
        self.min_size_m = 0.15
        self.memory_s = 15.0
        self.memory_top_m = 0.70     # taller things stay in view at any distance
        self.memory_from_m = 0.70    # closer cells may be the robot's own hands: never remembered
        self.memory_hold_m = 1.30    # the floor is out of view closer than ~0.9 m (1.1 m leaning back)
        self.max_speed_mps = 2.5     # closing speed that must still be confirmed
        self.min_cloud_points = 500.0  # within max_range_m; a normal frame has several thousand
        self.lidar_height_m = 1.17   # only the first guess; measured from the floor afterwards
        for key, value in kw.items():
            if not hasattr(self, key):
                raise KeyError("unknown filter parameter " + key)
            setattr(self, key, float(value))


class Floor(object):
    """Floor plane z = z0 + sx * dx + sy * dy around the robot (map axes), slowly tracked."""

    def __init__(self, lidar_height):
        self.lidar_height = lidar_height
        self.z0, self.sx, self.sy = None, 0.0, 0.0
        self.ok_at = self.began_at = None
        self.state = "default"

    def at(self, dx, dy):
        return self.z0 + self.sx * dx + self.sy * dy

    def move(self, dx, dy):
        """The robot moved: z0 is the floor height under it."""
        if self.z0 is not None:
            self.z0 += self.sx * dx + self.sy * dy

    def age(self, now):
        """Seconds since the last good fit (since the start if there was none)."""
        return now - (self.began_at if self.ok_at is None else self.ok_at)

    def update(self, now, dx, dy, z, r, lidar_z):
        if self.began_at is None:
            self.began_at = now
        near = (r > 0.6) & (r < 4.0)
        fresh = self.z0 is None or self.ok_at is None or now - self.ok_at > 2.0
        if fresh:
            # Lowest strong layer 0.95-1.40 m below the lidar: a raised platform may
            # return more points than the floor around it, but the floor is below it.
            rel = z[near] - lidar_z
            hist, edges = np.histogram(rel, bins=np.arange(-1.40, -0.949, 0.02))
            smooth = np.convolve(hist, (1, 1, 1), "same")
            strong = np.flatnonzero((smooth >= 60) & (smooth >= 0.25 * smooth.max()))
            if not len(strong):
                return self._hold(lidar_z)
            k = strong[0]
            while k + 1 < len(smooth) and smooth[k + 1] > smooth[k]:
                k += 1
            guess = np.full(int(near.sum()), lidar_z + edges[k] + 0.01)
        else:
            guess = self.at(dx[near], dy[near])
        x, y, h = dx[near], dy[near], z[near]
        keep = np.abs(h - guess) <= 0.06
        c = None
        for band in (0.04, 0.03):
            if keep.sum() < 80:
                break
            a = np.column_stack((np.ones(int(keep.sum())), x[keep], y[keep]))
            spread = np.linalg.eigvalsh(np.cov(np.vstack((x[keep], y[keep]))))
            if spread[0] < 0.25:                # seen in a narrow strip: height only
                sx, sy = (0.0, 0.0) if fresh else (self.sx, self.sy)
                c = np.array([np.median(h[keep] - sx * x[keep] - sy * y[keep]), sx, sy])
            else:
                c = np.linalg.lstsq(a, h[keep], rcond=None)[0]
            keep = np.abs(h - (c[0] + c[1] * x + c[2] * y)) <= band
        if (c is None or keep.sum() < 80 or np.hypot(c[1], c[2]) > 0.05
                or not 0.95 <= lidar_z - c[0] <= 1.40):
            return self._hold(lidar_z)
        gain = 1.0 if fresh else 0.3
        if self.z0 is None:
            self.z0 = c[0]
        self.z0 += gain * (c[0] - self.z0)
        self.sx += gain * (c[1] - self.sx)
        self.sy += gain * (c[2] - self.sy)
        self.ok_at, self.state = now, "fit"
        self.lidar_height = lidar_z - self.z0

    def _hold(self, lidar_z):
        if self.z0 is None or self.ok_at is None:
            self.z0, self.sx, self.sy, self.state = lidar_z - self.lidar_height, 0.0, 0.0, "default"
        else:
            self.state = "held"


def _spread(values):
    return float(np.percentile(values, 95) - np.percentile(values, 5))


def has_volume(points, size):
    """points (N, 3) of one low group. True for a box, False for a cable or a thin edge."""
    if len(points) < 8:
        return False
    xy = points[:, :2] - points[:, :2].mean(axis=0)
    _val, axes = np.linalg.eigh(np.cov(xy.T))
    along, across = xy @ axes[:, 1], xy @ axes[:, 0]
    if _spread(along) < size:
        return False
    if _spread(across) >= size:
        return True
    # Seen from the front only: an upright face, i.e. at least `size` of its length where the
    # returns of one 5 cm column span 8 cm in height. A sagging cable spans 1-3 cm per column.
    column = np.floor(along / 0.05).astype(int)
    tall = sum(1 for k in np.unique(column) if np.ptp(points[column == k, 2]) >= 0.08)
    return tall * 0.05 >= size


def _dilate(grid, times=1):
    """8-neighbourhood OR (or sum for counts); OR can be repeated."""
    if grid.dtype == bool:
        if times > 1:
            grid = _dilate(grid, times - 1)
        out = grid.copy()
        out[1:] |= grid[:-1]
        out[:-1] |= grid[1:]
        wide = out.copy()
        wide[:, 1:] |= out[:, :-1]
        wide[:, :-1] |= out[:, 1:]
        return wide
    out = grid.copy()
    out[1:] += grid[:-1]
    out[:-1] += grid[1:]
    wide = out.copy()
    wide[:, 1:] += out[:, :-1]
    wide[:, :-1] += out[:, 1:]
    return wide


class Result(object):
    def __init__(self, ranges, status):
        self.ranges, self.status = ranges, status


class ObstacleFilter(object):
    """update(t, xyz_base, R, t_map) -> Result; ranges as a LaserScan around base_link."""

    def __init__(self, params=None):
        self.p = params or FilterParams()
        self.n = 2 * int(np.ceil((self.p.max_range_m + 0.5) / self.p.cell_m)) + 1
        self.floor = Floor(self.p.lidar_height_m)
        self.last_xy = self.last_z = self.last_t = None
        self._reset_grids()

    def _reset_grids(self):
        n = self.n
        self.origin = None                       # map cell index of grid cell (0, 0)
        self.hits = deque([np.zeros((n, n), bool) for _ in range(3)], maxlen=3)
        self.tall_n = deque([np.zeros((n, n), np.int32) for _ in range(3)], maxlen=3)
        self.low_pts = deque([np.zeros((0, 3)) for _ in range(3)], maxlen=3)
        self.since = np.full((n, n), np.inf)     # confirmed without a gap since
        self.seen = np.full((n, n), -np.inf)     # last confirmed
        self.tall_at = np.full((n, n), -np.inf)  # last return above memory_top_m
        self.mem = np.zeros((n, n), bool)
        self.floor_n = np.zeros((n, n))          # recent floor returns (decaying)
        self.unseen_s = np.zeros((n, n))         # not confirmed although far enough away to be seen
        self.box = np.zeros((4, n, n))           # x0, y0, x1, y1 (map) of the cell's last returns

    def forget(self):
        """Drop every remembered cell (by hand, after somebody looked)."""
        self.mem[:] = False
        self.since[:] = np.inf

    def _shift(self, a, di, dj, fill):
        out = np.full_like(a, fill)
        n = self.n
        if abs(di) < n and abs(dj) < n:
            src = a[max(0, di):n + min(0, di), max(0, dj):n + min(0, dj)]
            out[max(0, -di):n + min(0, -di), max(0, -dj):n + min(0, -dj)] = src
        return out

    def _recentre(self, x, y):
        c = self.p.cell_m
        want = (int(np.floor(x / c)) - self.n // 2, int(np.floor(y / c)) - self.n // 2)
        if self.origin is None:
            self.origin = want
            return
        di, dj = want[0] - self.origin[0], want[1] - self.origin[1]
        if not (di or dj):
            return
        for ring, fill in ((self.hits, False), (self.tall_n, 0)):
            for k in range(3):
                ring[k] = self._shift(ring[k], di, dj, fill)
        self.since = self._shift(self.since, di, dj, np.inf)
        self.seen = self._shift(self.seen, di, dj, -np.inf)
        self.tall_at = self._shift(self.tall_at, di, dj, -np.inf)
        self.mem = self._shift(self.mem, di, dj, False)
        self.floor_n = self._shift(self.floor_n, di, dj, 0.0)
        self.unseen_s = self._shift(self.unseen_s, di, dj, 0.0)
        self.box = np.stack([self._shift(b, di, dj, 0.0) for b in self.box])
        self.origin = want

    def _cells(self, pts):
        ij = np.floor(pts[:, :2] / self.p.cell_m).astype(int) - np.array(self.origin)
        return ij[:, 0], ij[:, 1]

    def _low_groups(self, tall):
        """Cells of low groups with volume (over the last 3 frames), outside tall cells."""
        out = np.zeros((self.n, self.n), bool)
        pts = np.concatenate(list(self.low_pts))
        if not len(pts):
            return out
        i, j = self._cells(pts)
        ok = (i >= 0) & (j >= 0) & (i < self.n) & (j < self.n)
        ok[ok] = ~tall[i[ok], j[ok]]
        pts, i, j = pts[ok], i[ok], j[ok]
        if not len(pts):
            return out
        key = i * self.n + j
        order = np.argsort(key, kind="stable")
        cells, start = np.unique(key[order], return_index=True)
        members = dict(zip(cells.tolist(), np.split(order, start[1:])))
        todo = set(members)
        while todo:
            stack, group = [todo.pop()], []
            while stack:
                k = stack.pop()
                group.append(k)
                for step in (-self.n - 1, -self.n, -self.n + 1, -1, 1, self.n - 1, self.n, self.n + 1):
                    if k + step in todo:
                        todo.remove(k + step)
                        stack.append(k + step)
            idx = np.concatenate([members[k] for k in group])
            if has_volume(pts[idx], self.p.min_size_m):
                g = np.array(group)
                out[g // self.n, g % self.n] = True
        return out

    def update(self, now, xyz_base, rotation, translation):
        p = self.p
        xyz = np.asarray(xyz_base, dtype=np.float64)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        R, t = np.asarray(rotation, float), np.asarray(translation, float)
        if R[2, 2] <= 0.7:
            raise ValueError("base_link is not upright")
        pts = xyz @ R.T + t
        dx, dy, z = pts[:, 0] - t[0], pts[:, 1] - t[1], pts[:, 2]
        r = np.hypot(dx, dy)
        ok = (r >= RANGE_MIN) & (r <= p.max_range_m)
        pts, dx, dy, z, r = pts[ok], dx[ok], dy[ok], z[ok], r[ok]
        if len(pts) < p.min_cloud_points:
            raise ValueError("only %d points within %.0f m" % (len(pts), p.max_range_m))

        dt = 0.1 if self.last_t is None else max(now - self.last_t, 0.0)
        self.last_t = now
        if self.last_xy is not None:
            mx, my = t[0] - self.last_xy[0], t[1] - self.last_xy[1]
            if np.hypot(mx, my) > 0.5:           # relocalized: old cells are somewhere else
                self._reset_grids()
                self.floor = Floor(self.floor.lidar_height)
            else:
                self.floor.move(mx, my)
                # The body moves < 0.03 m up or down per frame. More is the localization: the
                # floor moves with it, or 2 s of floor become low obstacles (and stay in memory).
                mz = t[2] - self.last_z
                if abs(mz) > 0.05 + 0.2 * min(dt, 0.5) and self.floor.z0 is not None:
                    self.floor.z0 += mz
        self.last_xy, self.last_z = (t[0], t[1]), t[2]
        self._recentre(t[0], t[1])
        self.floor.update(now, dx, dy, z, r, t[2])
        h = z - self.floor.at(dx, dy)

        n = self.n
        i, j = self._cells(pts)
        tall_pt = (h >= p.tall_m) & (h <= p.top_m)
        low_pt = (h >= p.low_m) & (h < p.tall_m)
        flat_pt = np.abs(h) < 0.06
        count = np.zeros((n, n), np.int32)
        np.add.at(count, (i[tall_pt], j[tall_pt]), 1)
        top = np.zeros((n, n))
        both = tall_pt | low_pt
        np.maximum.at(top, (i[both], j[both]), h[both])
        self.floor_n *= 0.8
        np.add.at(self.floor_n, (i[flat_pt], j[flat_pt]), 1.0)

        self.tall_n.append(count)
        dense = _dilate(self.tall_n[0] + self.tall_n[1] + self.tall_n[2]) >= p.min_points
        tall = (count > 0) & dense
        self.low_pts.append(np.column_stack((pts[low_pt, :2], h[low_pt])))
        low = self._low_groups(tall)
        here = np.zeros((n, n), bool)
        here[i[low_pt], j[low_pt]] = True
        self.hits.append(tall | (low & here))

        # A front moving v * dt is still found within v * dt - 1 cell: it is a few cells deep.
        reach = int(min(max(np.ceil(p.max_speed_mps * dt / p.cell_m - 1.0), 2), 4))
        a, b, c = self.hits                      # oldest .. newest
        confirmed = (c & _dilate(a | b, reach)) | (b & _dilate(a, reach))

        k = i[both] * n + j[both]
        for axis, pick, start in ((0, np.minimum, np.inf), (1, np.minimum, np.inf),
                                  (0, np.maximum, -np.inf), (1, np.maximum, -np.inf)):
            side = np.full(n * n, start)
            pick.at(side, k, pts[both, axis])
            slot = self.box[axis + (2 if start < 0 else 0)].reshape(-1)
            slot[k] = side[k]

        # Memory for low things that stand still and then vanish below the field of view.
        self.since[confirmed & ~np.isfinite(self.since)] = now
        self.seen[confirmed] = now
        self.since[~confirmed & (now - self.seen > 0.3) & ~self.mem] = np.inf
        # A wall or a person is thinly sampled: one frame without a high return is not "low".
        self.tall_at[top >= p.memory_top_m] = now
        centre = (np.arange(n) + 0.5) * p.cell_m
        far = np.hypot(centre[:, None] + self.origin[0] * p.cell_m - t[0],
                       centre[None, :] + self.origin[1] * p.cell_m - t[1])
        self.mem |= (confirmed & (now - self.since >= 0.5) & (top > 0) & (far > p.memory_from_m)
                     & ~_dilate(now - self.tall_at < 1.0))
        self.unseen_s[far > p.memory_hold_m] += min(dt, 1.0)
        self.unseen_s[confirmed] = 0.0
        gone = ~confirmed & (((now - self.seen > 0.8) & (self.floor_n >= 3.0))
                             | (self.unseen_s > p.memory_s))
        self.mem &= ~gone
        self.since[gone] = np.inf

        ranges = np.full(BEAMS, np.inf)
        yaw = np.arctan2(R[1, 0], R[0, 0])
        inside = both & confirmed[i, j]
        self._project(ranges, dx[inside], dy[inside], yaw)
        # Cells without a point in this frame: the area of their last returns, not the whole
        # cell, or a wall at 0.50 m reads 0.40 m now and then and the robot may not turn.
        absent = confirmed | self.mem
        absent[i[inside], j[inside]] = False
        ci, cj = np.nonzero(absent)
        if len(ci):
            gx, gy = np.meshgrid(np.linspace(0.0, 1.0, 4), np.linspace(0.0, 1.0, 4))
            x0, y0, x1, y1 = self.box[:, ci, cj][:, :, None]
            x = (x0 + gx.ravel() * (x1 - x0) - t[0]).ravel()
            y = (y0 + gy.ravel() * (y1 - y0) - t[1]).ravel()
            self._project(ranges, x, y, yaw)
        status = {"floor": self.floor.state, "floor_age_s": round(self.floor.age(now), 1),
                  "lidar_height_m": round(float(t[2] - self.floor.z0), 3),
                  "points": int(len(pts)), "tall_cells": int((confirmed & tall).sum()),
                  "low_cells": int((confirmed & ~tall).sum()), "memory_cells": int(self.mem.sum()),
                  "ignored_low_points": int((low_pt & ~confirmed[i, j]).sum())}
        return Result(ranges.astype(np.float32), status)

    @staticmethod
    def _project(ranges, dx, dy, yaw):
        r = np.hypot(dx, dy)
        a = np.arctan2(dy, dx) - yaw
        a = np.arctan2(np.sin(a), np.cos(a))
        k = np.floor((a - ANGLE_MIN) / ANGLE_INCREMENT).astype(int)
        ok = (r >= RANGE_MIN) & (k >= 0) & (k < BEAMS)
        np.minimum.at(ranges, k[ok], r[ok])
