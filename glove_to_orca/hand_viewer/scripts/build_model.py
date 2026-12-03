"""Builds the viewer assets: glove.glb (Glove_v9e split into links), orca.glb (ORCA v2 ghost in the glove frame), model.json (joints)."""
import sys, json; sys.path.insert(0,'/home/user/scripts')
from axes_all import *      # GA (glove encoder axes), OA, G fit (Rm,t), orca
import trimesh
OUT='/home/user/work/out/'
S=json.load(open('/home/user/work/oc_sign.json'))
QCAD=dict(index_abd=4.7,middle_abd=0.2,ring_abd=-8.3,pinky_abd=-15.9,index_mcp=0.3,middle_mcp=0.3,ring_mcp=0.3,pinky_mcp=-0.5,
          index_pip=0,middle_pip=0,ring_pip=0,pinky_pip=0,thumb_cmc=-3.1,thumb_abd=0,thumb_mcp=19.4,thumb_dip=0)
QU={k:S[k]*v for k,v in QCAD.items()}
F={'index':'Index','middle':'Middle','ring':'Ring','pinky':'Pinky'}
# ---- links: name -> parts
L={'camera':['Camera_Arm_ORCApose v1','Camera_Jaw','Camera_OAK-D_Pro_dummy'],
   'palm':['Palm','PCB_82x50_dummy',
           'Thumb_3382H_T1','Thumb_Bearing_4x8x3_T1d','Thumb_Bearing_4x8x3_T1d2','Thumb_Bearing_4x8x3_T1q']}
for f,K in F.items():
    L['palm']+= [K+'_3382H_AA',K+'_AA_Bearing_4x8x3_1',K+'_AA_Bearing_4x8x3_2']
    ap=[K+'_AA_Pin3x33',K+'_AA_DTip',K+'_AA_SleeveLower',K+'_3382H_MCP']
    if f in ('index','pinky'):
        L['palm'].append(K+'_AA_Bearing_4x8x3_3')
        ap+=[K+'_AA_Bracket',K+'_AA_PinLower3x7',K+'_AA_SleeveBase',K+'_MCP_Bearing_4x8x3']
        L[f+'_pp']=[K+'_Proximal',K+'_3382H_PIP',K+'_PIP_Bearing_4x8x3']
    else:
        ap+=[K+'_MCP_CheekRadial',K+'_MCP_CheekUlnar']
        L[f+'_pp']=[K+'_Proximal',K+'_3382H_PIP']+[K+'_MCP_'+n for n in ['Bearing_4x8x3_H','Bearing_4x8x3_L1','Bearing_4x8x3_L2',
                   'Pin2x10_H','Pin2x10_L','RingH','SleeveH','SleeveL_1','SleeveL_2']]
        L[f+'_gear']=[K+'_MCP_Gear']
    L[f+'_ap']=ap; L[f+'_dp']=[K+'_Distal']
L['index_ap'].append('SOLID')
L['thumb_tp']=['Thumb_TP','Thumb_Bearing_4x8x3_T2a','Thumb_Bearing_4x8x3_T2b','Thumb_3382H_T2']
L['thumb_ap']=['Thumb_AP','Thumb_3382H_T3','Thumb_Bearing_4x8x3_T3']
L['thumb_pp']=['Thumb_PP','Thumb_3382H_T4','Thumb_Bearing_4x8x3_T4']
L['thumb_dp']=['Thumb_DP']
used=sum(L.values(),[]); missing=set(IDX)-set(used); assert not missing, missing
assert len(used)==len(set(used))
# ---- joints (glove)
def ax(k):
    """glove axis, oriented so a positive orca_core angle is a right-handed turn about it"""
    po,do=orca.jaxis_q(k,QU); do=S[k]*(Rm@do); pg,dg=GA[k]
    if k in ('middle_mcp','ring_mcp'): return Rm@po+t, do          # geared: link turns about ORCA's MCP axis
    return pg, dg*np.sign(dg@do)
J=[]
for f in F:
    J.append(dict(joint=f+'_abd',parent='palm',child=f+'_ap'))
    J.append(dict(joint=f+'_mcp',parent=f+'_ap',child=f+'_pp'))
    J.append(dict(joint=f+'_pip',parent=f+'_pp',child=f+'_dp'))
for a,b,j in [('palm','thumb_tp','thumb_cmc'),('thumb_tp','thumb_ap','thumb_abd'),('thumb_ap','thumb_pp','thumb_mcp'),('thumb_pp','thumb_dp','thumb_dip')]:
    J.append(dict(joint=j,parent=a,child=b))
for j in J:
    p,u=ax(j['joint']); j.update(p=p.round(4).tolist(),u=u.round(6).tolist(),q0=QCAD[j['joint']],ratio=1.0)
for f in ('middle','ring'):   # pinion on the MCP encoder: 128:32 external mesh -> -4x the finger
    pg,dg=GA[f+'_mcp']; mj=[j for j in J if j['joint']==f+'_mcp'][0]; u=dg*np.sign(dg@np.array(mj['u']))
    J.append(dict(joint=f+'_mcp',parent=f+'_ap',child=f+'_gear',p=pg.round(4).tolist(),u=u.round(6).tolist(),q0=QCAD[f+'_mcp'],ratio=-4.0))
# ---- colours
def col(n):
    if '3382H' in n: return (40,70,160)
    if 'Bearing' in n or 'Pin' in n or 'Sleeve' in n or 'RingH' in n: return (170,170,175)
    if 'DTip' in n or n=='SOLID': return (230,120,40)
    if n.startswith('Camera') : return (60,60,60)
    if n.startswith('PCB'): return (30,110,60)
    if n=='Palm': return (200,200,195)
    if 'Gear' in n: return (220,180,60)
    if 'Proximal' in n or 'Thumb_PP' in n or 'Thumb_AP' in n: return (235,235,235)
    if 'Distal' in n or 'Thumb_DP' in n: return (245,245,245)
    return (225,225,220)
sc=trimesh.Scene()
for ln,parts in L.items():
    ms=[]
    for n in parts:
        m=trimesh.load(f'/home/user/work/mesh/{n}.ply'); 
        if '3382H' in n: m=m.simplify_quadric_decimation(face_count=2500) if hasattr(m,'simplify_quadric_decimation') else m
        m=trimesh.graph.smooth_shade(m,angle=np.radians(30))
        m.visual=trimesh.visual.ColorVisuals(m,vertex_colors=np.tile(np.array(col(n)+(255,),np.uint8),(len(m.vertices),1)))
        ms.append(m)
    m=trimesh.util.concatenate(ms); sc.add_geometry(m,node_name=ln,geom_name=ln)
sc.export(OUT+'glove.glb',include_normals=True)
# ---- ORCA ghost: links in the glove frame at orca q=0
import xml.etree.ElementTree as ET
r=orca.r; D=orca.D
joints=[j for j in r.findall('joint')]
parent_of={j.find('child').get('link'):j for j in joints}
def body(l):   # follow fixed joints up to the moving body
    while l in parent_of and parent_of[l].get('type')=='fixed' and not l.endswith('carpals'): l=parent_of[l].find('parent').get('link')
    return l
osc=trimesh.Scene(); OJ=[]
links={}
for l in r.findall('link'):
    n=l.get('name')
    for v in l.findall('visual'):
        fn=v.find('geometry/mesh').get('filename').split('/')[-1]
        if any(s in fn for s in ['ForeArm','TopTower']): continue
        o=v.find('origin'); m=trimesh.load(D+'assets/right/'+fn)
        m.apply_transform(G@orca.W(n)@orca.T(o.get('xyz','0 0 0') if o is not None else '0 0 0',o.get('rpy','0 0 0') if o is not None else '0 0 0'))
        links.setdefault(body(n),[]).append(m)
for n,ms in links.items():
    m=trimesh.util.concatenate(ms)
    if len(m.faces)>20000: m=m.simplify_quadric_decimation(face_count=20000)
    m=trimesh.graph.smooth_shade(m,angle=np.radians(30))
    osc.add_geometry(m,node_name='orca:'+n,geom_name='orca:'+n)
for j in joints:
    if j.get('type')!='revolute': continue
    n=j.get('name').replace('right_','')
    if n=='wrist': continue
    po,do=orca.jaxis(n); OJ.append(dict(joint=n,parent='orca:'+body(j.find('parent').get('link')),child='orca:'+body(j.find('child').get('link')),
        p=(Rm@po+t).round(4).tolist(),u=(S[n]*(Rm@do)).round(6).tolist(),q0=0.0,ratio=1.0))
osc.export(OUT+'orca.glb',include_normals=True)
json.dump(dict(source='Glove_v9e.stp',units='mm',glove=dict(links=list(L),joints=J),orca=dict(links=['orca:'+k for k in links],joints=OJ),
               orca_roms={k:list(v) for k,v in __import__('json').load(open('/home/user/work/roms.json')).items()}),open(OUT+'model.json','w'),indent=1)
print({k:len(v) for k,v in L.items()}); print('orca links',list(links)); print(len(J),len(OJ))
