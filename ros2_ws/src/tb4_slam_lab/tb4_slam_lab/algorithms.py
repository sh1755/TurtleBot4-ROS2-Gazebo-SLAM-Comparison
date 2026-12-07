"""Pure NumPy/SciPy SE(2), point-to-point ICP and inverse sensor model."""
import numpy as np
from scipy.spatial import cKDTree


def wrap(a):
    return (a + np.pi) % (2*np.pi) - np.pi


def transform(pose, points):
    x, y, a = pose
    c, s = np.cos(a), np.sin(a)
    return np.asarray(points) @ np.array([[c, s], [-s, c]]) + [x, y]


def compose(a, b):
    return np.r_[transform(a, np.array([b[:2]]))[0], wrap(a[2]+b[2])]


def inverse(p):
    x,y,a = p
    return np.r_[transform([0,0,-a], np.array([[-x,-y]]))[0], wrap(-a)]


def between(a,b):
    return compose(inverse(a), b)


def fit_rigid(source, target):
    """Least-squares proper rotation mapping source points onto target."""
    a, b = source.mean(0), target.mean(0)
    u, _, vt = np.linalg.svd((source-a).T @ (target-b))
    R = vt.T @ u.T
    if np.linalg.det(R) < 0:
        vt[-1] *= -1
        R = vt.T @ u.T
    t = b - R @ a
    return np.r_[t, np.arctan2(R[1,0], R[0,0])]


def icp(source, target, guess, max_distance=.35, iterations=25, min_pairs=25):
    """Estimate T_target_source. Return pose, RMSE, inlier fraction, pair count.

    Initial guess from odometry; gated nearest-neighbour associations;
    rejected correspondences do not contribute to the rigid transform.
    """
    source, target = np.asarray(source), np.asarray(target)
    pose = np.array(guess, dtype=float)
    if len(source)<min_pairs or len(target)<min_pairs:
        return pose, float('inf'), 0., 0
    tree = cKDTree(target)
    for _ in range(iterations):
        moved = transform(pose, source)
        d, idx = tree.query(moved)
        good = d < max_distance
        if good.sum() < min_pairs:
            break
        delta = fit_rigid(moved[good], target[idx[good]])
        pose = compose(delta, pose)
        if np.linalg.norm(delta[:2]) < 1e-4 and abs(delta[2]) < 1e-4:
            break
    d, _ = tree.query(transform(pose, source))
    good = d < max_distance
    n = int(good.sum())
    rmse = float(np.sqrt(np.mean(d[good]**2))) if n else float('inf')
    return pose, rmse, n/len(source), n


def accept_icp(pose, guess, rmse, fraction, pairs):
    delta = between(guess, pose)
    return (pairs >= 25 and fraction >= .45 and rmse <= .12
            and np.linalg.norm(delta[:2]) <= .30 and abs(delta[2]) <= .30)


def scan_arrays(ranges, angle_min, increment, range_min, range_max, cap=8., stride=3):
    """Skip NaN/invalid ranges; retain max-range rays as free-only."""
    r=np.asarray(ranges,dtype=float)[::stride]
    a=angle_min+np.arange(0,len(ranges),stride)*increment
    limit=min(float(range_max),float(cap))
    valid=(np.isfinite(r)&(r>=range_min)) | np.isposinf(r)
    r,a=r[valid],a[valid]
    hit=np.isfinite(r)&(r<limit)
    r=np.minimum(r,limit)
    return np.column_stack([r*np.cos(a),r*np.sin(a)]), hit


def line_cells(x0,y0,x1,y1):
    dx,dy=abs(x1-x0),-abs(y1-y0)
    sx=1 if x0<x1 else -1; sy=1 if y0<y1 else -1
    err=dx+dy
    while True:
        yield x0,y0
        if x0==x1 and y0==y1: break
        e2=2*err
        if e2>=dy: err+=dy; x0+=sx
        if e2<=dx: err+=dx; y0+=sy


class Grid:
    def __init__(self,size=40.,resolution=.05):
        self.res=float(resolution); self.n=int(round(size/self.res)); self.origin=-self.n*self.res/2
        self.logodds=np.zeros((self.n,self.n),np.float32)
        self.seen=np.zeros((self.n,self.n),bool)

    def cell(self,p):
        return tuple(np.floor((np.asarray(p)-self.origin)/self.res).astype(int))

    def update(self,pose,points,hit):
        start=self.cell(pose[:2]); ends=transform(pose,points)
        free=set(); occupied=set()
        for end,is_hit in zip(ends,hit):
            cells=list(line_cells(*start,*self.cell(end)))
            for x,y in cells[:-1] if is_hit else cells:
                if 0<=x<self.n and 0<=y<self.n: free.add((x,y))
            if is_hit:
                x,y=cells[-1]
                if 0<=x<self.n and 0<=y<self.n: occupied.add((x,y))
        for coords,inc in ((free-occupied,-.40),(occupied,.85)):
            if coords:
                xy=np.array(list(coords)); x,y=xy.T
                self.logodds[y,x]=np.clip(self.logodds[y,x]+inc,-4,4); self.seen[y,x]=True

    def occupancy(self):
        p=np.rint(100/(1+np.exp(-self.logodds))).astype(np.int8)
        p[~self.seen]=-1
        return p
