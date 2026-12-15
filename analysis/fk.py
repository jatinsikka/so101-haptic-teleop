"""Forward kinematics of the SO-101 gripper tip (gripper_frame_link) from the repo's URDF."""
import os, numpy as np, xml.etree.ElementTree as ET
U=os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','src','so101_description','urdf','so101.urdf')
r=ET.parse(U).getroot(); J={j.find('child').get('link'):j for j in r.findall('joint')}
def rpy(a):
    r_,p,y=a; cr,sr,cp,sp,cy,sy=np.cos(r_),np.sin(r_),np.cos(p),np.sin(p),np.cos(y),np.sin(y)
    return np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])@np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])@np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
def axrot(ax,q):
    ax=np.array(ax)/np.linalg.norm(ax); K=np.array([[0,-ax[2],ax[1]],[ax[2],0,-ax[0]],[-ax[1],ax[0],0]])
    return np.eye(3)+np.sin(q)*K+(1-np.cos(q))*K@K
chain=[]; link='gripper_frame_link'
while link in J: chain.append(J[link]); link=J[link].find('parent').get('link')
chain=chain[::-1]
NAMES={'shoulder_pan':'q_shoulder_pan','shoulder_lift':'q_shoulder_lift','elbow_flex':'q_elbow_flex','wrist_flex':'q_wrist_flex','wrist_roll':'q_wrist_roll'}
def tip(qd):
    T=np.eye(4)
    for j in chain:
        o=j.find('origin'); M=np.eye(4); M[:3,:3]=rpy([float(v) for v in o.get('rpy').split()]); M[:3,3]=[float(v) for v in o.get('xyz').split()]
        T=T@M
        if j.get('type')=='revolute':
            R=np.eye(4); R[:3,:3]=axrot([float(v) for v in j.find('axis').get('xyz').split()], qd[NAMES[j.get('name')]]); T=T@R
    return T[:3,3]
