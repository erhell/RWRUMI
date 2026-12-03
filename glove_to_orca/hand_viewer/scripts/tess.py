import sys; sys.path.insert(0,'/home/user/scripts')
from geo import *
import trimesh, os
os.makedirs('/home/user/work/mesh',exist_ok=True)
from concurrent.futures import ProcessPoolExecutor
def one(n):
    sh=part(n); v,t=sh.tessellate(0.08,0.25)
    V=np.array([p.toTuple() for p in v]); T=np.array(t)
    m=trimesh.Trimesh(V,T,process=True); m.export(f'/home/user/work/mesh/{n}.ply')
    return n,len(m.faces),m.bounds.round(1).tolist()
if __name__=='__main__':
    with ProcessPoolExecutor(4) as ex:
        for n,nf,b in ex.map(one,list(IDX)): print('%-32s %8d %s'%(n,nf,b))
