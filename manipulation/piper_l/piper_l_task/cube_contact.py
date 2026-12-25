"""Phase-local expected-contact checks; no blanket allowed-collision matrix.

Uses an oriented observed box, as D1 makeAttachedObject does. Contacts with the
arm, camera, mount or non-target objects are never exempted. Model checks are
not force/contact certification and never grant hardware authority.
"""
import numpy as np
from .geometry import transform, vector

WORLD_CUBE='grasp_cube'
HELD_CUBE='held/yellow_cube'
TABLE='grasp_table'
FINGERS={'gripper_link1','gripper_link2'}
CARRIED={'lift','carry','return_to_lift','replace','lift_30mm_above_top','replace_to_grasp_height'}
FINGER_PHASES=CARRIED|{'close_on_cube','open_release'}


class CubeContactModel:
    def __init__(self,cube,grasp_tcp,*,padding_m=.002,table_padding_m=.002):
        self.cube=cube;self.pose=transform(cube['pose_base'])
        self.dimensions=vector(cube['dimensions_m'])
        self.n=vector(cube['normal']);self.offset=float(cube['table_offset_m'])
        if not .001<=padding_m<=.004 or not .001<=table_padding_m<=.004:
            raise ValueError('explicit bounded uncertainty padding required')
        self.padding=padding_m;self.table_padding=table_padding_m
        self.grasp_tcp=transform(grasp_tcp)
        self.tcp_from_cube=np.linalg.inv(self.grasp_tcp)@self.pose
        minimum=.025
        maximum=.20 if cube.get('class_name') in ('bowl','zucchini') else .08
        if not np.all((self.dimensions>=minimum)&(self.dimensions<=maximum)):
            raise ValueError('measured tabletop cube dimensions required')

    def object_pose(self,phase,tcp):
        return transform(tcp)@self.tcp_from_cube if phase in CARRIED else self.pose.copy()

    def separation(self,pose):
        pose=transform(pose)
        from .object_shapes import components
        if self.cube.get('shape','box')=='ellipsoid':
            extent=float(np.linalg.norm((pose[:3,:3].T@self.n)*(self.dimensions/2)))
        elif self.cube.get('shape')=='hollow_bowl':
            extent=max(float(-((pose@np.array(c['pose']))[:3,3]-pose[:3,3])@self.n +
                (np.abs((pose@np.array(c['pose']))[:3,:3].T@self.n)@(np.array(c['dimensions'])/2) if c['type']=='box' else
                c['dimensions'][0]/2*abs((pose@np.array(c['pose']))[:3,2]@self.n)+c['dimensions'][1]*np.linalg.norm((pose@np.array(c['pose']))[:3,:2].T@self.n)))
                for c in components(self.cube,0.))
        else:extent=float(np.abs(pose[:3,:3].T@self.n)@(self.dimensions/2))
        return float(pose[:3,3]@self.n+self.offset-extent)

    def expected_contact(self,phase,bodies,position,depth,tcp,width):
        pair=set(bodies);tcp=transform(tcp);position=vector(position)
        if not np.isfinite(depth) or not 0<=depth<=self.padding+self.table_padding+.001:
            return False
        objname=HELD_CUBE if phase in CARRIED else WORLD_CUBE
        pose=self.object_pose(phase,tcp)
        if pair=={TABLE,objname}:
            sep=self.separation(pose)
            # Known support contact or bounded padding overlap as it separates.
            # The physical box may never penetrate the measured table >1mm.
            return (-.001<=sep<=self.padding+self.table_padding+.001
                and abs(position@self.n+self.offset)<=self.padding+self.table_padding+.001)
        if phase not in FINGER_PHASES or objname not in pair or not (pair-{objname})<=FINGERS:
            return False
        if len(pair)!=2 or not np.isfinite(width):return False
        local=tcp[:3,:3].T@(position-tcp[:3,3])
        # After attach, evaluate contact against the moving object's top, not
        # its old table position. The grip transform stays fixed throughout lift.
        height=self.dimensions[2];top=pose[:3,3]+.5*height*pose[:3,2]
        # Carry may rotate the object. Expected finger contact is rigid-body
        # invariant; world/table normal is used only for table separation.
        contact_up=pose[:3,2] if phase in CARRIED else self.n
        clearance=float((tcp[:3,3]-top)@contact_up)
        if clearance>-.005:return False
        if self.cube.get('class_name')=='zucchini':
            if clearance<-height+.007:return False
        else:
            from .cube_grasp import MINIMUM_FINGER_SUPPORT_CLEARANCE_M
            from .finger_contact_geometry import finger_support_clearance
            if finger_support_clearance(tcp,width,self.n,self.offset)<MINIMUM_FINGER_SUPPORT_CLEARANCE_M:
                return False
        # D1 permits target/finger touch links. Restrict that permission to
        # the actual stock distal30mm CAD, including toe flank facets.
        # Finger bases and all other robot/environment pairs remain forbidden.
        if not (-.030<=local[2]<=.003 and abs(local[0])<=.030):return False
        from .finger_contact_geometry import distal_contact_witness
        from .tool_geometry import stock_gripper_geometry
        finger=next(iter(pair-{objname}));index=int(finger[-1])
        flange_tcp=stock_gripper_geometry(width)['flange_from_tcp']
        witness=distal_contact_witness(local,width,index,flange_tcp)
        if witness is None:return False
        relative=pose[:3,:3].T@(position-pose[:3,3])
        from .object_shapes import contains
        # FCL may report a point on the penetrated finger surface rather
        # than on the target boundary. Bound its distance using the independently
        # capped contact depth; this is not a whole-link or phase exemption.
        if not contains(self.cube,relative,self.padding+.002+depth):return False
        world_witness=tcp[:3,:3]@witness+tcp[:3,3]
        relative_witness=pose[:3,:3].T@(world_witness-pose[:3,3])
        # FCL collides against our enclosing tessellated mesh, not the ideal
        # analytic ellipsoid. Account for its analytically bounded inflation
        # when testing the CAD witness; no physical body/scene is shrunk.
        from .object_shapes import enclosure_error
        mesh_error=enclosure_error(self.cube,self.padding)
        if not contains(self.cube,relative_witness,self.padding+mesh_error+depth):return False
        # D1 permits intended target/finger contact via touch_links; it does
        # not require the jaw gap to equal a centred object's projected width.
        # Contact may start on one finger before bilateral closure. Keep the
        # phase, body, distal-CAD, object-boundary and depth checks above.
        # Physical retention is checked by gripper feedback and the lift task,
        # never inferred from this collision classification.
        return True
