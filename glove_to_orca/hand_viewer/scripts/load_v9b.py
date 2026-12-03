import sys, os, json
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.BRepTools import BRepTools
from OCP.TopLoc import TopLoc_Location
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
src=sys.argv[1]; out=sys.argv[2]
doc=TDocStd_Document(TCollection_ExtendedString("doc"))
r=STEPCAFControl_Reader(); r.SetNameMode(True); r.SetColorMode(True)
st=r.ReadFile(src); print('read',st)
r.Transfer(doc)
st_=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def name(l):
    a=TDataStd_Name()
    if l.FindAttribute(TDataStd_Name.GetID_s(),a): return a.Get().ToExtString()
    return '?'
info=[]
def walk(label, loc, path):
    from OCP.TDF import TDF_Label
    if st_.IsReference_s(label):
        ref=TDF_Label(); st_.GetReferredShape_s(label,ref)
        l2=loc.Multiplied(st_.GetLocation_s(label))
        walk(ref,l2,path+[name(label)])
        return
    if st_.IsAssembly_s(label):
        seq=TDF_LabelSequence(); st_.GetComponents_s(label,seq)
        for i in range(1,seq.Length()+1):
            walk(seq.Value(i),loc,path+[name(label)])
        return
    shp=st_.GetShape_s(label).Moved(loc)
    nm=name(label)
    fn=os.path.join(out,'%03d_%s.brep'%(len(info),nm.replace(' ','_').replace('/','_')))
    BRepTools.Write_s(shp,fn)
    b=Bnd_Box(); BRepBndLib.Add_s(shp,b)
    if b.IsVoid(): print("void",nm); return
    x0,y0,z0,x1,y1,z1=b.Get()
    p=GProp_GProps(); BRepGProp.VolumeProperties_s(shp,p)
    ns=0; e=TopExp_Explorer(shp,TopAbs_SOLID)
    while e.More(): ns+=1; e.Next()
    c=p.CentreOfMass()
    info.append(dict(name=nm,path='/'.join(path),file=fn,bb=[x0,y0,z0,x1,y1,z1],vol=p.Mass(),nsol=ns,com=[c.X(),c.Y(),c.Z()]))
roots=TDF_LabelSequence(); st_.GetFreeShapes(roots)
for i in range(1,roots.Length()+1): walk(roots.Value(i),TopLoc_Location(),[])
json.dump(info,open(os.path.join(out,'index.json'),'w'),indent=1)
for d in info: print('%-40s %-30s vol=%9.1f n=%d bb=%s'%(d['name'],d['path'][-30:],d['vol'],d['nsol'],' '.join('%.1f'%v for v in d['bb'])))
