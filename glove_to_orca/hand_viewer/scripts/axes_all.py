import sys; sys.path.insert(0,'/home/user/scripts')
from geo import *; import orca
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
def enc(n): return axis_of(part(n),2.28,2.29)
F={'index':'Index','middle':'Middle','ring':'Ring','pinky':'Pinky'}
GA={}
for f,K in F.items():
    GA[f+'_abd']=enc(K+'_3382H_AA'); GA[f+'_pip']=enc(K+'_3382H_PIP'); GA[f+'_mcp']=enc(K+'_3382H_MCP')
for i,n in enumerate(['cmc','abd','mcp','dip']): GA['thumb_'+n]=enc(f'Thumb_3382H_T{i+1}')
OA={k:orca.jaxis(k) for k in GA}
FIT=[f+'_abd' for f in F]+['thumb_cmc']
def resid(x, keys=FIT):
    Rm=Rot.from_rotvec(x[:3]).as_matrix(); t=x[3:]
    r=[]
    for k in keys:
        po,do=OA[k]; pg,dg=GA[k]
        for s in (-30,0,30):
            q=Rm@(po+s*do)+t; w=q-pg; r.extend(w-(w@dg)*dg)
    return np.array(r)
x=least_squares(resid,np.zeros(6)).x
Rm=Rot.from_rotvec(x[:3]).as_matrix(); t=x[3:]
G=np.eye(4);G[:3,:3]=Rm;G[:3,3]=t
if __name__=='__main__':
    print('rot deg',np.degrees(np.linalg.norm(x[:3])).round(2),'t',t.round(2))
    for k in GA:
        po,do=OA[k]; po=Rm@po+t; do=Rm@do; pg,dg=GA[k]
        w=po-pg; dist=np.linalg.norm(w-(w@dg)*dg)
        print('%-12s angle %6.2f  dist %6.2f  sign %+d %s'%(k,np.degrees(np.arccos(min(1,abs(do@dg)))),dist,np.sign(do@dg),'FIT' if k in FIT else ''))
