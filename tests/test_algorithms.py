import numpy as np
from tb4_slam_lab.algorithms import *

def test_transform(): assert np.allclose(transform([1,2,np.pi/2],[[1,0]]),[[1,3]])
def test_inverse(): assert np.allclose(compose([2,3,.6],inverse([2,3,.6])),[0,0,0])
def test_between():
    a=[2,3,.6]; b=[-2,4,-.4]; assert np.allclose(compose(a,between(a,b)),b)
def test_wrap(): assert np.isclose(wrap(3*np.pi),-np.pi)
def test_rigid():
    rng=np.random.default_rng(4); p=rng.normal(size=(100,2)); truth=[.15,-.12,.14]; assert np.allclose(fit_rigid(p,transform(truth,p)),truth)
def test_icp():
    rng=np.random.default_rng(4); p=rng.normal(size=(200,2)); truth=[.15,-.12,.14]; pose,e,f,n=icp(p,transform(truth,p),[.13,-.1,.11]); assert np.allclose(pose,truth,atol=1e-3) and e<.001 and f>.99 and accept_icp(pose,[.13,-.1,.11],e,f,n)
def test_rejection(): assert not accept_icp([1,0,0],[0,0,0],.01,1.,100)
def test_sparse(): assert icp([[0,0]],[[0,0]],[0,0,0])[3]==0
def test_scan():
    p,h=scan_arrays([1,np.inf,np.nan,.01,9],0,.1,.1,10,8,1);assert len(p)==3 and h.tolist()==[True,False,False]
def test_bresenham(): assert list(line_cells(0,0,3,0))==[(0,0),(1,0),(2,0),(3,0)]
def test_grid():
    g=Grid(10,.1);g.update([0,0,0],[[1,0]],[True]);a=g.occupancy();x,y=g.cell([1,0]);assert a[y,x]>65; x,y=g.cell([.5,0]);assert a[y,x]<50;assert a[0,0]==-1

def test_max_range():
    g=Grid(10,.1);g.update([0,0,0],[[1,0]],[False]);x,y=g.cell([1,0]);assert g.occupancy()[y,x]<50
