"""Does a moved hip pitch servo fit? Smallest gaps between servo, thigh and hip over the full roll and pitch range.

    python tools/hip_fit.py        # needs mujoco, numpy, trimesh, python-fcl
"""
import mujoco,numpy as np,trimesh,sys
D=str(__import__('pathlib').Path(__file__).resolve().parent.parent/'ronin_stacks'/'v0.11')+'/'
m=mujoco.MjModel.from_xml_path(D+'ronin_humanoid_v0.11_jaw_scene.xml'); d=mujoco.MjData(m); d.qpos[:]=m.qpos0; mujoco.mj_forward(m,d)
def mesh(g):
    k=m.geom_dataid[g]; a,n,f,q=m.mesh_vertadr[k],m.mesh_vertnum[k],m.mesh_faceadr[k],m.mesh_facenum[k]
    return trimesh.Trimesh((m.mesh_vert[a:a+n]@d.geom_xmat[g].reshape(3,3).T+d.geom_xpos[g])*1000,m.mesh_face[f:f+q],process=False)
def sel(body,skip=()): return {m.geom(g).name:mesh(g) for g in range(m.ngeom) if m.geom(g).name and m.body(m.geom_bodyid[g]).name==body and m.geom_type[g]==7 and not any(s in m.geom(g).name for s in skip)}
fixed={**{k:v for k,v in sel('pelvis').items() if k in('pelvis','hip_ring_r','hip_ring_l','yaw_servo_r')},**sel('yaw_r')}
hip=sel('hip_r'); servo=hip['pitch_servo_r']; thigh=sel('thigh_r',('clip',))
ra=d.joint('right_hip_roll').xanchor*1000; pa=d.joint('right_hip_pitch').xanchor*1000
R=lambda ang,ax,p: trimesh.transformations.rotation_matrix(np.radians(ang),ax,p)
F=trimesh.collision.CollisionManager(); [F.add_object(k,v) for k,v in fixed.items()]
def test(dy,dz,rolls=(-25,-12,0,12),pits=(-100,-75,-50,-25,0,30)):
    T=trimesh.transformations.translation_matrix([0,dy,dz]); p=pa+[0,dy,dz]; out=[]
    for r in rolls:
        A=R(r,[0,1,0],ra)
        s,(n1,_)=F.min_distance_single(servo,A@T,return_name=True),(0,0)
        out.append((s[0],'pitch servo',s[1],r,None))
        for q in pits:
            M=A@R(q,[1,0,0],p)@T
            for k,v in thigh.items():
                e,n=F.min_distance_single(v,M,return_name=True); out.append((e,k,n,r,q))
    return out
if __name__=='__main__':
    for dy,dz in ((0,0),(20,0),(30,0),(43,0),(30,-8),(43,-8),(43,-15),(30,-15)):
        o=test(dy,dz); b={}
        for e in o:
            if e[0]<1.5: b.setdefault((e[1],e[2]),[]).append((e[3],e[4]))
        s=min(e for e in o if e[1]=='pitch servo'); t=min((e for e in o if e[1]!='pitch servo'),key=lambda e:e[0])
        print(f'back {dy} down {-dz}: servo clearance {s[0]:.1f} to {s[2]} at roll {s[3]}; leg {t[0]:.1f} {t[1]}-{t[2]} roll {t[3]} pitch {t[4]}; touching: {({k:v if len(v)<7 else str(len(v))+" poses" for k,v in b.items()})}',flush=True)
