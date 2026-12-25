"""Distances to stock CAD inner/distal finger patches, not whole-link exemptions."""
from functools import lru_cache
from pathlib import Path
import struct
import numpy as np
from .tool_geometry import stock_gripper_geometry

ROOT=Path(__file__).resolve().parents[1]

@lru_cache(maxsize=2)
def mesh(index):
    data=(ROOT/f'vendor/assets/agx_gripper/meshes/gripper_link{index}.stl').read_bytes()
    count=struct.unpack('<I',data[80:84])[0]
    if len(data)!=84+50*count:raise ValueError('pinned binary stock finger STL required')
    a=np.frombuffer(data,dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]),offset=84,count=count)
    return a['v'].astype(float),a['n'].astype(float)

def finger_surfaces(width,index,flange_from_tcp):
    if index not in (1,2):raise ValueError('stock finger index required')
    frames=stock_gripper_geometry(width)
    t=np.linalg.inv(flange_from_tcp)@frames['flange_from_fingers'][index-1]
    vertices,normals=mesh(index)
    vertices=vertices@t[:3,:3].T+t[:3,3];normals=normals@t[:3,:3].T
    # Inner side faces and distal end faces are contact patches. Outer side
    # and wrist-facing surfaces remain forbidden. The caller also bounds the
    # contact to the distal30mm, actual target boundary and penetration depth.
    inward=1. if index==1 else -1.
    allowed=(normals[:,1]*inward>.5)|(normals[:,2]>.5)
    return vertices,normals,allowed


def finger_support_clearance(tcp,width,normal,offset):
    """Closest stock finger CAD vertex to a measured support plane."""
    flange_from_tcp=stock_gripper_geometry(width)['flange_from_tcp']
    approach_normal=tcp[:3,:3].T@normal
    lowest=min(float(np.min(finger_surfaces(width,index,flange_from_tcp)[0]@approach_normal))
               for index in (1,2))
    return float(tcp[:3,3]@normal+offset+lowest)


def triangle_queries(point,tri,normal):
    normal=normal/np.maximum(np.linalg.norm(normal,axis=1)[:,None],1e-15)
    a,b,c=tri[:,0],tri[:,1],tri[:,2];p=np.asarray(point)
    height=np.sum((p-a)*normal,axis=1);projection=p-height[:,None]*normal
    u=b-a;v=c-a;w=projection-a
    uu=np.sum(u*u,axis=1);uv=np.sum(u*v,axis=1);vv=np.sum(v*v,axis=1)
    wu=np.sum(w*u,axis=1);wv=np.sum(w*v,axis=1);den=uu*vv-uv*uv
    safe=np.where(abs(den)>1e-20,den,1.)
    s=(vv*wu-uv*wv)/safe;r=(uu*wv-uv*wu)/safe
    inside=(abs(den)>1e-20)&(s>=0)&(r>=0)&(s+r<=1)
    distances=np.where(inside,abs(height),np.inf)
    closest=projection.copy()
    for start,end in ((a,b),(b,c),(c,a)):
        edge=end-start;fraction=np.sum((p-start)*edge,axis=1)/np.maximum(np.sum(edge*edge,axis=1),1e-20)
        nearest=start+np.clip(fraction,0,1)[:,None]*edge
        candidate=np.linalg.norm(p-nearest,axis=1);better=candidate<distances
        closest[better]=nearest[better];distances=np.minimum(distances,candidate)
    return distances,closest


def triangle_distances(point,tri,normal):
    return triangle_queries(point,tri,normal)[0]


def patch_distance(point,width,index,flange_from_tcp):
    vertices,normals,allowed=finger_surfaces(width,index,flange_from_tcp)
    if not np.any(allowed):return float('inf')
    return float(np.min(triangle_distances(point,vertices[allowed],normals[allowed])))


def distal_contact_witness(point,width,index,flange_from_tcp):
    """Bound a D1 touch-link contact to the actual stock distal finger CAD.

    Mesh/mesh FCL may return a deepest triangle vertex within the other body,
    not the intersection witness on its finite surface (FCL Intersect::
    intersect_Triangle/computeDeepestPoints). Its plane penetration depth is
    not the Euclidean distance of that vertex to the nearest finite triangle.
    D1 touch_links allows the target to contact either finger, including toe
    flanks. Stock toes have facets facing multiple directions: selecting only
    inward normals omits legitimate toe surfaces. Use distance to ALL actual
    CAD facets to reconstruct a finite-surface witness. The caller must check
    BOTH the reported vertex and this CAD witness against the target material;
    it independently caps depth and restricts phase and contacting bodies.
    """
    vertices,normals,allowed=finger_surfaces(width,index,flange_from_tcp)
    point=np.asarray(point,float)
    if point.shape!=(3,) or not np.isfinite(point).all():return None
    if not (-.030<=point[2]<=.003 and abs(point[0])<=.030):return None
    if (index==1 and point[1]>=0) or (index==2 and point[1]<=0):return None
    distances,closest=triangle_queries(point,vertices,normals)
    witness=closest[np.argmin(distances)]
    if not (-.030<=witness[2]<=.003 and abs(witness[0])<=.030):return None
    return witness
