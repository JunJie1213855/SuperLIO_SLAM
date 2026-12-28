#!/usr/bin/env python3
"""Evaluate TUM estimates on one common GT grid (SE3 alignment, no scale correction)."""
import argparse, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from evo.core import metrics
from evo.core.trajectory import PoseTrajectory3D
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--groundtruth',type=Path,required=True)
    parser.add_argument('--estimate',action='append',required=True,help='LABEL=PATH (TUM); repeat per method')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--max-gap',type=float,default=.2)
    parser.add_argument('--title',default='Trajectory comparison')
    parser.add_argument('--frame-note',default='Unverified; identity assumed')
    args=parser.parse_args()
    if not np.isfinite(args.max_gap) or args.max_gap<=0:parser.error('max-gap must be positive')
    def load(path):
        a=np.loadtxt(path,ndmin=2)
        if a.shape[1]!=8 or len(a)<2 or not np.isfinite(a).all() or (np.diff(a[:,0])<=0).any():
            raise ValueError(f'Invalid TUM trajectory: {path}')
        if (np.linalg.norm(a[:,4:8],axis=1)<1e-8).any():raise ValueError('Zero quaternion')
        return a
    truth=load(args.groundtruth);inputs={}
    for item in args.estimate:
        name,path=item.split('=',1)
        if name in inputs:parser.error('Duplicate estimate label')
        inputs[name]=load(path)
    t=truth[:,0];keep=np.ones(len(t),dtype=bool)
    # The common grid must also exclude gaps in the reference itself.
    for a in [truth,*inputs.values()]:
        right=np.clip(np.searchsorted(a[:,0],t),1,len(a)-1)
        keep &= (t>=a[0,0]) & (t<=a[-1,0]) & ((a[right,0]-a[right-1,0])<=args.max_gap)
    t=t[keep];tr=truth[keep]
    if len(t)<20:raise ValueError('Too few common poses for RPE and alignment')
    ref=PoseTrajectory3D(positions_xyz=tr[:,1:4],orientations_quat_wxyz=tr[:,[7,4,5,6]],timestamps=t)
    result={'method':'Common GT timestamps; linear position + SLERP; SE3 Umeyama, no scale correction',
            'gt_body_extrinsic':args.frame_note,'max_gap_s':args.max_gap,
            'matched_poses':len(t),'duration_s':float(t[-1]-t[0]),'results':{}}
    args.output.mkdir(parents=True,exist_ok=True)
    fig,axes=plt.subplots(1,2,figsize=(12,5))
    axes[0].plot(tr[:,1],tr[:,2],label='GT',color='black',lw=1.5)
    for name,a in inputs.items():
        p=np.column_stack([np.interp(t,a[:,0],a[:,i]) for i in [1,2,3]])
        q=Slerp(a[:,0],Rotation.from_quat(a[:,4:8]))(t).as_quat()[:,[3,0,1,2]]
        est=PoseTrajectory3D(positions_xyz=p,orientations_quat_wxyz=q,timestamps=t)
        est.align(ref,correct_scale=False)
        row={}
        for relation,key in [(metrics.PoseRelation.translation_part,'translation_m'),(metrics.PoseRelation.rotation_angle_deg,'rotation_deg')]:
            m=metrics.APE(relation);m.process_data((ref,est));row['ATE_'+key]={k:float(v) for k,v in m.get_all_statistics().items()}
            for delta in [1,10]:
                m=metrics.RPE(relation,delta=delta,delta_unit=metrics.Unit.frames);m.process_data((ref,est));row[f'RPE_{delta}frames_'+key]={k:float(v) for k,v in m.get_all_statistics().items()}
        result['results'][name]=row
        axes[0].plot(est.positions_xyz[:,0],est.positions_xyz[:,1],label=name,lw=1)
        axes[1].plot(t-t[0],np.linalg.norm(est.positions_xyz-ref.positions_xyz,axis=1),label=name,lw=.8)
    axes[0].set(xlabel='x (m)',ylabel='y (m)',title=args.title);axes[0].axis('equal')
    axes[1].set(xlabel='Time (s)',ylabel='Position error (m)',title='Absolute position error')
    for ax in axes:ax.legend();ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(args.output/'comparison.png',dpi=180);plt.close(fig)
    (args.output/'metrics.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
if __name__=='__main__':main()
