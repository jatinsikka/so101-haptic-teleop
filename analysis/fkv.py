# Vectorized forward kinematics of the SO-101 gripper tip (gripper_frame_link), same chain as fk.py.
import numpy as np
from fk import chain, rpy, NAMES
def axrot_v(ax,q):
    ax=np.array(ax,float)/np.linalg.norm(ax); K=np.array([[0,-ax[2],ax[1]],[ax[2],0,-ax[0]],[-ax[1],ax[0],0]])
    s=np.sin(q)[:,None,None]; c=np.cos(q)[:,None,None]
    return np.eye(3)[None]+s*K[None]+(1-c)*(K@K)[None]
def tip_v(df):
    N=len(df); T=np.repeat(np.eye(4)[None],N,0)
    for j in chain:
        o=j.find('origin'); M=np.eye(4); M[:3,:3]=rpy([float(v) for v in o.get('rpy').split()]); M[:3,3]=[float(v) for v in o.get('xyz').split()]
        T=T@M
        if j.get('type')=='revolute':
            R=np.repeat(np.eye(4)[None],N,0); R[:,:3,:3]=axrot_v([float(v) for v in j.find('axis').get('xyz').split()], df[NAMES[j.get('name')]].values); T=T@R
    return T[:,:3,3]
