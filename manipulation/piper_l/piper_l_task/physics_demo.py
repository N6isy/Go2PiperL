"""Standalone MuJoCo manipulation experiment; no hardware middleware.

Simulation ground-truth targets; fixed Go2-down platform; provisional mount,
TCP and servo/contact settings. No weld/teleport/attachment of held objects.
"""
import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path
import time

import mujoco
import numpy as np

from .physics_model import ARM_NAMES, FINGERS, ROOT, build_physics_model, config, initialize


class PhysicsTask:
    def __init__(self,model,data,settings,viewer=None):
        self.model,self.data,self.settings,self.viewer=model,data,settings,viewer
        self.joints=[model.joint(name).id for name in ARM_NAMES]
        self.qadr=np.array([model.jnt_qposadr[j] for j in self.joints])
        self.dadr=np.array([model.jnt_dofadr[j] for j in self.joints])
        self.acts=np.array([model.actuator(name+'_servo').id for name in ARM_NAMES])
        self.finger_acts=[model.actuator(name+'_servo').id for name in FINGERS]
        self.lower=model.jnt_range[self.joints,0]
        self.upper=model.jnt_range[self.joints,1]
        self.site=model.site('task_tcp').id
        self.planning=mujoco.MjData(model)
        self.phase='initializing'
        self.last_sync=0.
        self.log=[]
        self.payload=None
        self.progress=''
        self.wall_origin=time.monotonic()
        self.sim_origin=data.time

    def q(self):return self.data.qpos[self.qadr].copy()

    def update_planning(self,q):
        self.planning.qpos[:]=self.data.qpos
        self.planning.qpos[self.qadr]=q
        mujoco.mj_forward(self.model,self.planning)
        if self.payload is not None:
            address,relative=self.payload
            tcp=np.eye(4);tcp[:3,:3]=self.planning.site_xmat[self.site].reshape(3,3)
            tcp[:3,3]=self.planning.site_xpos[self.site]
            predicted=tcp@relative
            quat=np.empty(4);mujoco.mju_mat2Quat(quat,predicted[:3,:3].ravel())
            # Attached-object prediction ONLY in scratch collision-query data.
            # Never changes the stepped physical object's qpos or constraints.
            self.planning.qpos[address:address+3]=predicted[:3,3]
            self.planning.qpos[address+3:address+7]=quat
            mujoco.mj_forward(self.model,self.planning)

    def bad_contacts(self,data):
        result=[]
        for contact in data.contact:
            if contact.dist>=-.002:continue
            a=self.model.geom(contact.geom1).name or ''
            b=self.model.geom(contact.geom2).name or ''
            pair=(a,b)
            arm=any(n.startswith('collision_') or n=='camera_box_provisional' for n in pair)
            if not arm:continue
            # Intended pad-to-target contacts are allowed; not arm-ground/body.
            fingers=any('collision_gripper_link' in n for n in pair)
            obj=any(n.startswith('object_collision_') for n in pair)
            if fingers and obj:continue
            result.append((a,b,float(contact.dist)))
        return result

    def announce(self,phase):
        self.phase=phase
        print('MUJOCO PHASE:',phase,flush=True)
        self.log.append({'sim_time_s':float(self.data.time),'phase':phase})
        if self.viewer is not None:
            self.viewer.set_texts([(mujoco.mjtFontScale.mjFONTSCALE_150,
                mujoco.mjtGridPos.mjGRID_TOPLEFT,
                'Go2 DOWN + PiPER-L / MUJOCO\nPROVISIONAL MOUNT / SIM GROUND TRUTH',
                self.progress+'\n'+phase)])

    def step(self,seconds,realtime=False):
        for _ in range(max(1,int(seconds/self.model.opt.timestep))):
            if self.viewer is not None and not self.viewer.is_running():
                raise KeyboardInterrupt
            mujoco.mj_step(self.model,self.data)
            if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
                raise RuntimeError('nonfinite physics state')
            if self.data.time-self.last_sync>=1/30:
                self.last_sync=self.data.time
                bad=self.bad_contacts(self.data)
                if bad:raise RuntimeError('unintended arm contact: '+str(bad[:3]))
                if self.viewer is not None:self.viewer.sync()
                if realtime:
                    delay=self.wall_origin+(self.data.time-self.sim_origin)-time.monotonic()
                    if delay>0:time.sleep(min(delay,.05))

    def solve(self,position,rotation,seed):
        # Six-axis damped least-squares IK using MuJoCo's actual world Jacobian.
        p=np.asarray(position,dtype=float);rotation=np.asarray(rotation,dtype=float)
        if p.shape!=(3,) or rotation.shape!=(3,3) or not np.isfinite(p).all():
            raise ValueError('invalid simulation IK goal')
        rng=np.random.default_rng(16)
        best=None
        for attempt in range(12):
            q=np.clip(seed if attempt==0 else rng.uniform(self.lower,self.upper),self.lower,self.upper)
            for iteration in range(250):
                self.update_planning(q)
                current=self.planning.site_xmat[self.site].reshape(3,3)
                quaternion=np.empty(4)
                mujoco.mju_mat2Quat(quaternion,(rotation@current.T).ravel())
                if quaternion[0]<0:quaternion=-quaternion
                v=quaternion[1:];length=np.linalg.norm(v)
                angle=2*math.atan2(length,max(quaternion[0],0.))
                er=v*(angle/length) if length>1e-10 else np.zeros(3)
                ep=p-self.planning.site_xpos[self.site]
                if np.linalg.norm(ep)<.0015 and np.linalg.norm(er)<.015:
                    if not self.bad_contacts(self.planning):
                        cost=np.linalg.norm(q-seed)
                        if best is None or cost<best[0]:best=(cost,q.copy())
                    break
                jp=np.zeros((3,self.model.nv));jr=jp.copy()
                mujoco.mj_jacSite(self.model,self.planning,jp,jr,self.site)
                jac=np.vstack((jp[:,self.dadr],.2*jr[:,self.dadr]))
                error=np.r_[ep,.2*er]
                delta=jac.T@np.linalg.solve(jac@jac.T+.002**2*np.eye(6),error)
                delta*=min(1.,.08/(np.max(np.abs(delta))+1e-12))
                q=np.clip(q+delta,self.lower,self.upper)
            if best is not None and attempt>=2:break
        if best is None:raise RuntimeError('no collision-valid MuJoCo IK at '+str(p.tolist()))
        return best[1]

    def clear_chord(self,start,end):
        count=max(2,int(np.max(np.abs(end-start))/math.radians(1.))+2)
        for fraction in np.linspace(0,1,count):
            self.update_planning(start+(end-start)*fraction)
            if self.bad_contacts(self.planning):return False
        return True

    def move(self,label,target,realtime):
        self.announce(label)
        start=self.q()
        if not self.clear_chord(start,target):
            raise RuntimeError('direct joint path collides at '+label+'; no bypass or teleport')
        duration=max(.8,1.5*np.max(np.abs(target-start))/self.settings['arm_speed_rad_s'])
        begin=self.data.time
        while self.data.time-begin<duration:
            u=min(1.,(self.data.time-begin)/duration)
            self.data.ctrl[self.acts]=start+(target-start)*(3*u*u-2*u*u*u)
            self.step(.01,realtime)
        self.data.ctrl[self.acts]=target
        self.step(.5,realtime)
        if np.max(np.abs(self.q()-target))>math.radians(3.):
            raise RuntimeError('simulated servo endpoint failed: '+label)

    def grip(self,opening,realtime):
        if not 0<=opening<=.10:raise ValueError('invalid full gripper gap')
        self.data.ctrl[self.finger_acts]=[opening/2,-opening/2]
        self.step(1.,realtime)

    def cycle(self,class_name,realtime=False):
        park=self.q()
        body=self.model.body('object_'+class_name).id
        root=self.data.xpos[body].copy()
        offset={'yellow_cube':np.array([-.000787,-.000889,.025]),
                'bowl':np.array([-.00023,-.00005,.049]),
                'zucchini':np.array([.00047,-.00478,.01656])}[class_name]
        contact=root+offset
        if class_name=='bowl':
            # Pinch the wall BELOW the rim, not merely touch the top edge.
            contact[0]+=.052
            contact[2]-=.014
        closing=np.array([0.,1.,0.]) if class_name=='yellow_cube' else np.array([1.,0.,0.])
        z=np.array([0.,0.,-1.]);x=np.cross(closing,z)
        rotation=np.column_stack((x,closing,z))
        # Cube centre height, bowl rim and zucchini midsection use distinct
        # ground-truth geometry; no claim that perception has located these.
        pre=contact+[0,0,.10]
        grasp=contact.copy()
        lift=contact+[0,0,.18]
        release=np.array([*self.settings['basket_xy_m'],.19])
        prepared=[];seed=park
        for label,point in (('pregrasp',pre),('descend',grasp),('lift',lift)):
            target=self.solve(point,rotation,seed)
            if not self.clear_chord(seed,target):
                raise RuntimeError('planned '+label+' chord collides; no motion sent')
            prepared.append((label,target));seed=target
        release_rotation=np.diag([-1.,1.,-1.])
        drop=self.solve(release,release_rotation,park)
        # Only execute once the full planned route has passed contact checks.
        for a,b in ((seed,park),(park,drop),(drop,park)):
            if not self.clear_chord(a,b):
                raise RuntimeError('planned carry/drop/return chord collides; no motion sent')
        self.grip(.08,realtime)
        for label,target in prepared[:2]:self.move(class_name+'/'+label,target,realtime)
        self.announce(class_name+'/physical_close')
        self.grip(0.,realtime)
        before=self.data.xpos[body].copy()
        self.move(class_name+'/lift',prepared[2][1],realtime)
        lifted=float(self.data.xpos[body,2]-before[2])
        secured=lifted>.03
        if secured:
            tcp=np.eye(4);tcp[:3,:3]=self.data.site_xmat[self.site].reshape(3,3)
            tcp[:3,3]=self.data.site_xpos[self.site]
            obj=np.eye(4);obj[:3,:3]=self.data.xmat[body].reshape(3,3);obj[:3,3]=self.data.xpos[body]
            address=self.model.joint('object_'+class_name+'_free').qposadr[0]
            self.payload=(address,np.linalg.inv(tcp)@obj)
        print('PHYSICAL LIFT RESULT:',class_name,'lift_m=',round(lifted,4),'secured=',secured,flush=True)
        self.move(class_name+'/carry',park,realtime)
        self.move(class_name+'/release_approach',drop,realtime)
        self.announce(class_name+'/physical_open')
        self.grip(.08,realtime)
        self.payload=None
        self.step(1.,realtime)
        self.move(class_name+'/return',park,realtime)
        actual=self.data.xpos[body].copy()
        inside=np.linalg.norm(actual[:2]-release[:2])<.13 and actual[2]<.13
        return {'class_name':class_name,'physics_simulation':True,'used_ground_truth_target':True,
                'lift_m':lifted,'physical_lift_verified':secured,'object_in_bin':bool(inside),
                'object_attachment_or_weld_used':False,'robot_mount_measured':False}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--class-name',choices=('yellow_cube','bowl','zucchini','all'),default='yellow_cube')
    parser.add_argument('--show-collisions',action='store_true')
    parser.add_argument('--loop',action='store_true')
    parser.add_argument('--scene-only',action='store_true')
    parser.add_argument('--all-orders',action='store_true',help='six discovery orders, 18 physical attempts, then hold')
    args=parser.parse_args()
    if args.all_orders:
        if args.loop or args.scene_only:
            parser.error('--all-orders cannot combine with --loop or --scene-only')
        from .physics_matrix import run
        return run(headless=args.headless, show_collisions=args.show_collisions)
    settings=config();model=build_physics_model(settings,args.show_collisions);data=initialize(model,settings)
    context=nullcontext(None)
    if not args.headless:
        import mujoco.viewer
        context=mujoco.viewer.launch_passive(model,data)
    reports=[]
    try:
        with context as viewer:
            if viewer is not None:
                viewer.cam.lookat[:]=[.10,0,.30]
                viewer.cam.distance=1.65;viewer.cam.azimuth=135.;viewer.cam.elevation=-25.
                viewer.opt.geomgroup[3]=1 if args.show_collisions else 0
                viewer.opt.geomgroup[4]=1 if args.show_collisions else 0
            task=PhysicsTask(model,data,settings,viewer)
            task.step(1.,not args.headless)
            while True:
                if not args.scene_only:
                    names=('yellow_cube','zucchini','bowl') if args.class_name=='all' else (args.class_name,)
                    for name in names:
                        reports.append(task.cycle(name,not args.headless))
                    print(json.dumps({'reports':reports},ensure_ascii=False),flush=True)
                if args.headless:break
                task.announce('Finished / physics result printed; no hardware connection')
                if not args.loop or args.scene_only:
                    while viewer.is_running():task.step(.02,True)
                    break
                task.step(3.,True)
                print('SCENE RESET BETWEEN DEMOS (not a grasp attachment)',flush=True)
                mujoco.mj_resetData(model,data)
                fresh=initialize(model,settings)
                data.qpos[:]=fresh.qpos;data.qvel[:]=fresh.qvel;data.ctrl[:]=fresh.ctrl
                mujoco.mj_forward(model,data)
                task=PhysicsTask(model,data,settings,viewer);task.step(1.,True)
    except KeyboardInterrupt:
        pass
    except Exception as error:
        print('PHYSICS DEMO STOPPED:',error,flush=True)
        output=ROOT/'output';output.mkdir(exist_ok=True)
        (output/'physics_results.json').write_text(json.dumps({'reports':reports,'error':str(error)},indent=2))
        return 1
    output=ROOT/'output';output.mkdir(exist_ok=True)
    (output/'physics_results.json').write_text(json.dumps({'reports':reports},indent=2))
    return 0


if __name__=='__main__':raise SystemExit(main())
