"""HW5's planned boundary-violation metric, computed from the logs, compared with the experimenter's counts.
Real gripper tip from forward kinematics of the measured joint angles.
A violation is an interval (>= 50 ms) in which the tip lies inside an obstacle's enforced boundary
(radius + 1 cm margin + 3 cm link half-width, and below top + 4 cm) or below the table plane.
'contact range' uses radius + 3 cm (the gripper surface reaching the object surface)."""
import pandas as pd, numpy as np
from fkv import tip_v
OBS=[('bowl',0.325,0.156,0.0746,0.0794),('candle',0.302,-0.010,0.0524,0.0470),('candle',0.302,-0.010,0.0300,0.4001),('container',0.317,-0.190,0.0683,0.1969)]
PLANE=0.024
def intervals(mask,minlen=5):
    m=np.r_[False,mask,False]; d=np.diff(m.astype(int)); st=np.where(d==1)[0]; en=np.where(d==-1)[0]
    return int(((en-st)>=minlen).sum())
rows=[]
for p in ['S1','S2','S3','S4']:
    s=pd.read_csv(f'raw/{p}_samples.csv')
    for r,d in s.groupby('run'):
        P=tip_v(d); x,y,z=P[:,0],P[:,1],P[:,2]
        out=dict(participant=p,run=r)
        for extra,tag in [(0.04,'bnd'),(0.03,'cr')]:
            tot=0
            for name in ['bowl','candle','container']:
                m=np.zeros(len(d),bool)
                for n,xo,yo,ro,zt in OBS:
                    if n!=name: continue
                    m|=(np.hypot(x-xo,y-yo)<ro+extra)&(z<zt+extra)
                k=intervals(m); out[f'{tag}_{name}']=k; tot+=k
            out[f'{tag}_total']=tot
        out['table_viol']=intervals(z<PLANE)
        rows.append(out)
V=pd.DataFrame(rows)
T=pd.read_csv('trials_master.csv')
T=T[~T.exclude_proposed]
M=T[['participant','run','condition']].merge(V,on=['participant','run'])
M.to_csv('planned_metrics_by_trial.csv',index=False)
