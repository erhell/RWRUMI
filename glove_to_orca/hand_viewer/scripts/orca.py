import numpy as np, xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation as R
D='/home/user/work/orcahand_description/v2/models/'
def T(xyz,rpy):
    M=np.eye(4); M[:3,:3]=R.from_euler('xyz',[float(v) for v in rpy.split()]).as_matrix(); M[:3,3]=np.array([float(v) for v in xyz.split()])*1000; return M
r=ET.parse(D+'urdf/orcahand_right.urdf').getroot()
J={j.get('name'):j for j in r.findall('joint')}
par={j.find('child').get('link'):(j.find('parent').get('link'),T(j.find('origin').get('xyz','0 0 0'),j.find('origin').get('rpy','0 0 0'))) for j in r.findall('joint')}
def W(l):
    M=np.eye(4)
    while l in par: p,t=par[l]; M=t@M; l=p
    return M
def jaxis(n):
    j=J['right_'+n]; P=W(j.find('parent').get('link'))@T(j.find('origin').get('xyz'),j.find('origin').get('rpy'))
    a=np.array([float(v) for v in j.find('axis').get('xyz').split()]); a=P[:3,:3]@a; return P[:3,3], a/np.linalg.norm(a)
def rotm(a,th):
    a=np.asarray(a,float); K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
    return np.eye(3)+np.sin(th)*K+(1-np.cos(th))*K@K
cj={j.find('child').get('link'):j for j in r.findall('joint')}
def Wq(l,q):
    M=np.eye(4)
    while l in cj:
        j=cj[l]; o=j.find('origin'); Tj=T(o.get('xyz','0 0 0'),o.get('rpy','0 0 0'))
        n=j.get('name').replace('right_','')
        if j.get('type')=='revolute' and n in q:
            a=np.array([float(v) for v in j.find('axis').get('xyz').split()]); Rq=np.eye(4); Rq[:3,:3]=rotm(a/np.linalg.norm(a),np.radians(q[n])); Tj=Tj@Rq
        M=Tj@M; l=j.find('parent').get('link')
    return M
def jaxis_q(n,q):
    j=J['right_'+n]; o=j.find('origin'); P=Wq(j.find('parent').get('link'),q)@T(o.get('xyz'),o.get('rpy'))
    a=np.array([float(v) for v in j.find('axis').get('xyz').split()]); a=P[:3,:3]@a; return P[:3,3], a/np.linalg.norm(a)
