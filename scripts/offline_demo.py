#!/usr/bin/env python3
"""Synthetic point-cloud teaching benchmark, NOT a Gazebo/TurtleBot4 result."""
import sys,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'ros2_ws/src/tb4_slam_lab'))
from tb4_slam_lab.algorithms import transform,compose,inverse,between,icp,accept_icp

def main():
    rng=np.random.default_rng(27)
    world=rng.uniform([-3,-3],[5,5],(400,2))
    theta=np.linspace(0,2*np.pi,90); truth=np.column_stack([1.5*np.sin(theta),1.5*(1-np.cos(theta)),theta]);truth[:,2]=(truth[:,2]+np.pi)%(2*np.pi)-np.pi
    raw=truth[0].copy(); est=raw.copy(); od=[raw.copy()]; estimates=[est.copy()];accepted=[]
    def scan(p):
        visible=world[np.linalg.norm(world-p[:2],axis=1)<4.5]
        return transform(inverse(p),visible)+rng.normal(0,.008,visible.shape)
    prev=scan(truth[0])
    for i in range(1,len(truth)):
        actual=between(truth[i-1],truth[i]);guess=actual+np.array([.009,.001,.005])+rng.normal(0,.003,3)
        current=scan(truth[i]);pose,e,f,n=icp(current,prev,guess);ok=accept_icp(pose,guess,e,f,n)
        raw=compose(raw,guess);est=compose(est,pose if ok else guess);od.append(raw.copy());estimates.append(est.copy());accepted.append(ok);prev=current
    od=np.array(od);estimates=np.array(estimates)
    rmse=lambda p:float(np.sqrt(np.mean(np.sum((p[:,:2]-truth[:,:2])**2,axis=1))))
    out=ROOT/'docs'/'synthetic_example';out.mkdir(exist_ok=True)
    d={'source':'synthetic point clouds, not Gazebo','seed':27,'odometry_rmse_m':rmse(od),'icp_rmse_m':rmse(estimates),'accepted_icp_fraction':float(np.mean(accepted))}
    (out/'metrics.json').write_text(json.dumps(d,indent=2)+'\n')
    fig,ax=plt.subplots(figsize=(7,5));ax.plot(*truth[:,:2].T,label='Synthetic reference');ax.plot(*od[:,:2].T,'--',label='Biased odometry');ax.plot(*estimates[:,:2].T,label='ICP + odometry');ax.set_aspect('equal');ax.set_xlabel('x (m)');ax.set_ylabel('y (m)');ax.set_title('Synthetic teaching example (not Gazebo)');ax.grid(alpha=.3);ax.legend();fig.tight_layout();fig.savefig(out/'trajectories.png',dpi=150);plt.close(fig);print(json.dumps(d,indent=2))
if __name__=='__main__':main()
