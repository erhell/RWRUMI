import json, numpy as np, cadquery as cq
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
W='/home/user/work/v9e/'
IDX={d['name']:d for d in json.load(open(W+'index.json'))}
_c={}
def part(n):
    if n not in _c:
        s=TopoDS_Shape(); BRepTools.Read_s(s,IDX[n]['file'],BRep_Builder()); _c[n]=cq.Shape.cast(s)
    return _c[n]
def unit(v): v=np.asarray(v,float); return v/np.linalg.norm(v)
def cyls(sh):
    out=[]
    for f in sh.Faces():
        a=BRepAdaptor_Surface(f.wrapped)
        if a.GetType()!=GeomAbs_Cylinder: continue
        c=a.Cylinder(); ax=c.Axis(); p=ax.Location(); d=ax.Direction()
        out.append((c.Radius(),np.array([p.X(),p.Y(),p.Z()]),np.array([d.X(),d.Y(),d.Z()]),f.Area()))
    return out
def axis_of(sh, rmin=0, rmax=1e9):
    """axis of the cylinders (area weighted dominant direction); point = projected centre of mass"""
    cs=[c for c in cyls(sh) if rmin<=c[0]<=rmax]
    best=max(cs,key=lambda c:c[3]); d=unit(best[2])
    grp=[c for c in cs if abs(abs(c[2]@d)-1)<1e-3]
    # point: area-weighted mean of axis points, projected perpendicular to d
    P=np.array([c[1]-(c[1]@d)*d for c in grp]); A=np.array([c[3] for c in grp])
    p=(P*A[:,None]).sum(0)/A.sum()
    com=np.array(sh.Center().toTuple()); p=p+((com-p)@d)*d
    return p,d
