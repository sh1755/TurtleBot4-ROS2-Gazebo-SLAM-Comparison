#!/usr/bin/env python3
"""Offline comparison of actual recorded runs; no invented results."""
import argparse,csv,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    ap=argparse.ArgumentParser();ap.add_argument('runs',nargs='*',default=['odom','icp','graph']);a=ap.parse_args()
    root=Path(__file__).resolve().parents[1]/'results';out=root/'comparison';out.mkdir(parents=True,exist_ok=True)
    records=[];fig,axes=plt.subplots(2,len(a.runs),figsize=(4*len(a.runs),7),squeeze=False)
    for i,run in enumerate(a.runs):
        folder=root/run; ax,mp=axes[:,i];ax.set_title(run+' estimated path');mp.set_title(run+' saved occupancy map')
        if (folder/'poses.csv').exists():
            data=np.genfromtxt(folder/'poses.csv',delimiter=',',names=True);data=np.atleast_1d(data)
            if len(data):
                ax.plot(data['odom_x'],data['odom_y'],'--',label='odom frame');ax.plot(data['map_x'],data['map_y'],label='map frame');ax.legend(fontsize=8);ax.set_aspect('equal',adjustable='datalim');ax.set_xlabel('x (m)');ax.set_ylabel('y (m)')
        else:ax.text(.5,.5,'No pose log',ha='center',transform=ax.transAxes)
        if (folder/'map.pgm').exists():mp.imshow(plt.imread(folder/'map.pgm'),cmap='gray',vmin=0,vmax=255 if plt.imread(folder/'map.pgm').max()>1 else 1)
        else:mp.text(.5,.5,'No saved map',ha='center',transform=mp.transAxes)
        mp.axis('off')
        if (folder/'summary.json').exists():
            d=json.loads((folder/'summary.json').read_text());d['run']=run
            if (folder/'scan_metrics.csv').exists():
                x=np.atleast_1d(np.genfromtxt(folder/'scan_metrics.csv',delimiter=',',names=True))
                if len(x):
                    d['mean_scan_processing_ms']=float(np.mean(x['processing_ms']));d['icp_acceptance_fraction']=float(np.mean(x['icp_accepted'][1:])) if run!='odom' and len(x)>1 else None
            records.append(d)
    fig.suptitle('Recorded results – not ground truth; map and odom frames may differ');fig.tight_layout();fig.savefig(out/'comparison.png',dpi=160);plt.close(fig)
    keys=['run','pose_samples','estimated_path_length_m','start_end_estimate_distance_m','known_area_m2','free_area_m2','occupied_area_m2','resolution_m','mean_scan_processing_ms','icp_acceptance_fraction']
    with (out/'comparison.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys,extrasaction='ignore');w.writeheader();w.writerows(records)
    print(f'{len(records)} recorded runs. Output: {out}')
    if not records:print('No run summaries yet. Start the recorder during each simulation.')

if __name__=='__main__':main()
