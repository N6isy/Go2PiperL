"""D1 physical object collision volumes, shared by world and attached scenes.

Hollow bowl uses the original bottom+12 sloped walls, never a solid cylinder.
Zucchini uses an enclosing convex mesh of its measured ellipsoid. No global ACM.
"""
import math
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

ELLIPSOID_BANDS=24


def enclosure_error(body,padding):
    """Known radial over-enclosure from the collision mesh tessellation.

    The mesh scales every padded semi-axis by sec(pi/bands). This is geometry
    approximation error, not additional physical clearance or penetration.
    """
    if body.get('shape')!='ellipsoid':return 0.
    return float((max(body['dimensions_m'])/2+padding)*(1/math.cos(math.pi/ELLIPSOID_BANDS)-1))


def components(body,padding=.002):
    dims=np.asarray(body['dimensions_m'],float);shape=body.get('shape','box')
    if dims.shape!=(3,) or not np.isfinite(dims).all() or np.any(dims<=0):raise ValueError('invalid body dimensions')
    if shape=='box':return [dict(type='box',dimensions=(dims+2*padding).tolist(),pose=np.eye(4).tolist())]
    if shape=='ellipsoid':
        # Hull of points scaled outward by the angular covering bound. Unlike
        # an inscribed UV mesh this does not shrink the physical ellipsoid.
        count=48;bands=ELLIPSOID_BANDS;cover=1/math.cos(math.pi/bands)
        vertices=[]
        for lat in range(bands+1):
            a=math.pi*lat/bands
            for lon in range(count):
                b=2*math.pi*lon/count
                vertices.append(np.array([math.sin(a)*math.cos(b),math.sin(a)*math.sin(b),math.cos(a)])*(dims/2+padding)*cover)
        vertices=np.unique(np.round(vertices,12),axis=0);hull=ConvexHull(vertices)
        return [dict(type='mesh',vertices=vertices.tolist(),triangles=hull.simplices.tolist(),pose=np.eye(4).tolist())]
    if shape!='hollow_bowl':raise ValueError('unsupported physical collision shape')
    p=body['physical_profile'];scale=dims[0]/(2*p['radius_m']);h=dims[2];result=[]
    bottom=np.eye(4);bottom[:3,3]=[0,0,p['bottom_thickness_m']/2-h/2]
    result.append(dict(type='cylinder',dimensions=[p['bottom_thickness_m']+2*padding,
        p['bottom_cylinder_radius_m']*scale+padding],pose=bottom.tolist()))
    dr=(p['radius_m']-p['bottom_radius_m'])*scale;dz=p['wall_top_z_m']-p['wall_bottom_z_m'];slope=math.atan2(dr,dz)
    radius=(p['radius_m']+p['bottom_radius_m'])*scale/2;z=(p['wall_top_z_m']+p['wall_bottom_z_m'])/2-h/2
    for i in range(p['wall_segments']):
        a=2*math.pi*i/p['wall_segments'];c,s=math.cos(a),math.sin(a)
        tangent=np.array([-s,c,0]);normal=np.array([-math.cos(slope)*c,-math.cos(slope)*s,math.sin(slope)])
        pose=np.eye(4);pose[:3,:3]=np.column_stack((tangent,normal,np.cross(tangent,normal)));pose[:3,3]=[radius*c,radius*s,z]
        result.append(dict(type='box',dimensions=[2*(radius*math.tan(math.pi/p['wall_segments'])+.0008)+2*padding,
            p['wall_thickness_m']*scale+2*padding,math.hypot(dr,dz)+2*padding],pose=pose.tolist()))
    return result


def collision_object(body,name,frame,pose,*,padding=.002):
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive,Mesh,MeshTriangle
    from geometry_msgs.msg import Pose,Point
    co=CollisionObject(id=name,operation=CollisionObject.ADD);co.header.frame_id=frame
    for c in components(body,padding):
        t=np.asarray(pose)@np.asarray(c['pose']);p=Pose()
        p.position.x,p.position.y,p.position.z=map(float,t[:3,3])
        p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,Rotation.from_matrix(t[:3,:3]).as_quat())
        if c['type']=='mesh':
            m=Mesh();m.vertices=[Point(x=float(v[0]),y=float(v[1]),z=float(v[2])) for v in c['vertices']]
            m.triangles=[MeshTriangle(vertex_indices=list(map(int,f))) for f in c['triangles']]
            co.meshes.append(m);co.mesh_poses.append(p)
        else:
            co.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX if c['type']=='box' else SolidPrimitive.CYLINDER,dimensions=c['dimensions']))
            co.primitive_poses.append(p)
    return co


def contains(body,point,margin):
    # Test material, not the empty bowl cavity. Reuse exact decomposition.
    p=np.asarray(point)
    if body.get('shape')=='ellipsoid':
        # Euclidean distance to the physical ellipsoid. Adding margin to each
        # semi-axis is not a true offset surface and misclassifies oblique
        # fingertip contacts on an elongated object.
        axes=np.asarray(body['dimensions_m'])/2
        if np.sum((p/axes)**2)<=1:return True
        lo=0.;hi=float(np.linalg.norm(axes*p))
        for _ in range(55):
            t=(lo+hi)/2
            if np.sum((axes*p/(t+axes*axes))**2)>1:lo=t
            else:hi=t
        closest=axes*axes*p/(hi+axes*axes)
        return bool(np.linalg.norm(p-closest)<=margin+1e-10)
    for c in components(body,margin):
        t=np.asarray(c['pose']);v=t[:3,:3].T@(p-t[:3,3])
        if c['type']=='box' and np.all(abs(v)<=np.array(c['dimensions'])/2):return True
        if c['type']=='cylinder' and abs(v[2])<=c['dimensions'][0]/2 and np.linalg.norm(v[:2])<=c['dimensions'][1]:return True
    return False
