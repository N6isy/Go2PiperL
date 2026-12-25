"""Optional MoveIt action client: PLAN ONLY, isolated offline ROS domain.

No ExecuteTrajectory, trajectory publisher, driver enable or CAN interface.
The manufacturer mock MoveIt stack must already be running in domain 51.
"""
from __future__ import annotations

import json
import math
import os
import time
import copy
from pathlib import Path

from scipy.spatial.transform import Rotation

from .geometry import transform,rotation_from_up


def plan_request(request_path, *, support_report=None):
    if os.environ.get("ROS_DOMAIN_ID") != "51":
        raise RuntimeError("offline planning requires ROS_DOMAIN_ID=51; never use live Go2 domain 0")
    request = request_path if isinstance(request_path, dict) else json.loads(Path(request_path).read_text())
    if request.get("frame") != "base_link" or request.get("tcp_link") != "tcp_link":
        raise ValueError("explicit official MoveIt base_link/tcp_link frames required")
    waypoints = request.get("waypoints", [{"phase": "target", "target_matrix": request.get("target_matrix")}])
    if not isinstance(waypoints, list) or not 1 <= len(waypoints) <= 12:
        raise ValueError("one to twelve explicit offline waypoints required")
    for waypoint in waypoints:
        if 'joint_target' in waypoint:
            from .lifecycle import bounded
            bounded(waypoint['joint_target'])
        else:transform(waypoint["target_matrix"])
    from .offline_moveit_daemon import wait_for_active_lease
    wait_for_active_lease()
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, BoundingVolume, JointConstraint,CollisionObject,AttachedCollisionObject
    from moveit_msgs.srv import GetCartesianPath, GetStateValidity,ApplyPlanningScene
    from geometry_msgs.msg import Pose
    from shape_msgs.msg import SolidPrimitive
    from rcl_interfaces.srv import GetParameters
    rclpy.init()
    node = rclpy.create_node("piper_l_offline_plan_only")
    samples = []
    sub = node.create_subscription(JointState, "/piper_l/control/joint_states",
                                   lambda m: samples.append(m), qos_profile_sensor_data)
    client = ActionClient(node, MoveGroup, "/piper_l/move_action")
    cartesian = node.create_client(GetCartesianPath, "/piper_l/compute_cartesian_path")
    validity = node.create_client(GetStateValidity, "/piper_l/check_state_validity")
    def wait(future, timeout):
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError("MoveIt action timeout; no execution requested")
        return future.result()
    try:
        deadline = time.monotonic()+8.
        while not samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not samples or not set(f"joint{i}" for i in range(1, 7)) <= set(samples[-1].name):
            raise RuntimeError("PiPER-L mock joint state unavailable; do not substitute D1")
        if not client.wait_for_server(timeout_sec=5.):
            raise RuntimeError("isolated official MoveIt server unavailable")
        if not validity.wait_for_service(timeout_sec=3.):
            raise RuntimeError("state validity service unavailable")
        initial = copy.deepcopy(samples[-1])
        if 'start_joints_rad' in request:
            from .lifecycle import bounded
            q=bounded(request['start_joints_rad'])
            gap=request.get('gripper_opening_m')
            if gap is None or not math.isfinite(gap) or not 0<=gap<=.1:raise ValueError('explicit measured gripper opening required')
            initial.name=[f'joint{i}' for i in range(1,7)]+['gripper']
            initial.position=list(q)+[gap]
        state = copy.deepcopy(initial)
        attachments=[]
        if request.get('attached_cube'):
            import numpy as np
            cube=request['attached_cube'];local=transform(cube['tcp_from_cube'])
            dims=np.asarray(cube['dimensions_m'],float)
            if dims.shape!=(3,) or not np.isfinite(dims).all() or not np.all((dims>=.025)&(dims<=(.20 if cube.get('body',{}).get('class_name') in ('bowl','zucchini') else .08))):
                raise ValueError('bounded attached cube dimensions required')
            attached=AttachedCollisionObject();attached.link_name='tcp_link'
            attached.object.id='held/yellow_cube';attached.object.operation=CollisionObject.ADD
            attached.object.header.frame_id='tcp_link'
            from .object_shapes import collision_object
            body=cube.get('body',dict(dimensions_m=dims.tolist(),shape='box'))
            attached.object=collision_object(body,'held/yellow_cube','tcp_link',local)
            # Planning uses D1 touch-link semantics; the independent phase
            # checker still examines location/depth of every finger contact.
            attached.touch_links=['gripper_link1','gripper_link2'];attachments=[attached]
        report = []
        checked_points=0
        require_go2_body = (
            request.get('require_go2_body') is True
            or (
                isinstance(request.get('table_plane'), dict)
                and request['table_plane'].get('source')
                == 'manual_go2_mode7_ground'
            )
        )
        if request.get('require_camera_housing') or require_go2_body:
            import xml.etree.ElementTree as ET
            params=node.create_client(GetParameters,'/piper_l/move_group/get_parameters')
            if not params.wait_for_service(timeout_sec=3):raise RuntimeError('cannot verify actual planner camera model')
            description=wait(params.call_async(GetParameters.Request(names=['robot_description'])),5.)
            robot=ET.fromstring(description.values[0].string_value)
            if robot.find("link[@name='wrist_d435i_housing']") is None:
                raise RuntimeError('planner is missing the required wrist camera housing')
            if request.get('require_camera_mount') and robot.find("link[@name='wrist_camera_mount']") is None:
                raise RuntimeError('planner is missing the registered camera mount')
            if require_go2_body:
                from .table_support import go2_body_is_fixed
                if not go2_body_is_fixed(description.values[0].string_value):
                    raise RuntimeError('Go2 planner body envelope missing')
        if 'table_plane' in request:
            import numpy as np
            plane=request['table_plane'];n=np.asarray(plane['normal'],float);offset=plane['offset_m']
            from .cube_grasp import minimum_normal_z
            if n.shape!=(3,) or not np.isfinite(n).all() or abs(np.linalg.norm(n)-1)>.001 or n[2]<minimum_normal_z(support_report) or not math.isfinite(offset):
                raise ValueError('reviewed horizontal tabletop plane required')
            apply=node.create_client(ApplyPlanningScene,'/piper_l/apply_planning_scene')
            if not apply.wait_for_service(timeout_sec=3.):raise RuntimeError('table scene service absent')
            center=-(offset+.005+.25)*n
            p=Pose();p.position.x,p.position.y,p.position.z=map(float,center)
            p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,Rotation.from_matrix(rotation_from_up(n)).as_quat())
            table=CollisionObject(id='observed_table',operation=CollisionObject.ADD)
            table.header.frame_id='base_link'
            table.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[2.,2.,.5])];table.primitive_poses=[p]
            scene=ApplyPlanningScene.Request();scene.scene.is_diff=True;scene.scene.world.collision_objects=[table]
            if request.get('no_contact_cube') or request.get('coarse_observation_hint'):
                if request.get('coarse_observation_hint'):
                    from .observation_envelope import coarse_obstacle
                    obstacle=coarse_obstacle(request['coarse_observation_hint'])
                else:
                    from .return_ready import empty_obstacle
                    obstacle=empty_obstacle(**request['no_contact_cube'])
                up=np.asarray(obstacle['normal']);radius=obstacle['radius_m'];height=obstacle['height_m']
                co=CollisionObject(id='no_contact_cube_envelope',operation=CollisionObject.ADD);co.header.frame_id='base_link'
                co.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[height,radius])]
                cp=Pose();center=obstacle['center']
                cp.position.x,cp.position.y,cp.position.z=map(float,center)
                cp.orientation.x,cp.orientation.y,cp.orientation.z,cp.orientation.w=map(float,Rotation.from_matrix(rotation_from_up(up)).as_quat())
                co.primitive_poses=[cp];scene.scene.world.collision_objects.append(co)
            if not wait(apply.call_async(scene),5.).success:raise RuntimeError('table scene not applied')
            from .table_support import apply_fixed_table_support
            apply_fixed_table_support(node,lambda future:wait(future,5.),apply,
                static_scene_obstacles=(('no_contact_cube_envelope',)
                    if request.get('no_contact_cube') or request.get('coarse_observation_hint') else ()))

        def valid_start():
            check = GetStateValidity.Request()
            check.robot_state.joint_state = state
            check.robot_state.attached_collision_objects=attachments
            check.robot_state.is_diff = True
            result=wait(validity.call_async(check), 5.)
            if not result.valid:
                raise RuntimeError("planned start collides; no implicit start-state jiggle: "+str(
                    [(c.contact_body_1,c.contact_body_2) for c in result.contacts]))

        def goal_for(conditions):
            goal = MoveGroup.Goal()
            goal.planning_options.plan_only = True
            goal.request.group_name = "arm"
            goal.request.allowed_planning_time = 5.
            goal.request.num_planning_attempts = 1
            goal.request.max_velocity_scaling_factor = .1
            goal.request.max_acceleration_scaling_factor = .1
            goal.request.start_state.joint_state = state
            goal.request.start_state.attached_collision_objects=attachments
            goal.request.start_state.is_diff = True
            goal.request.goal_constraints = [conditions]
            handle = wait(client.send_goal_async(goal), 8.)
            if not handle.accepted:
                raise RuntimeError("MoveIt plan request rejected")
            result = wait(handle.get_result_async(), 15.)
            if result.status != 4 or result.result.error_code.val != 1:
                raise RuntimeError(f"MoveIt planning failed: {result.result.error_code.val}")
            return result.result.planned_trajectory.joint_trajectory

        def advance(trajectory, phase, fraction=None):
            nonlocal checked_points
            if not trajectory.points:
                raise RuntimeError("MoveIt returned empty trajectory")
            if 'table_plane' in request:
                # Validate every moving link, including camera fixed children,
                # on a <=1degree grid along the returned joint-space path.
                import numpy as np
                values=dict(zip(state.name,state.position))
                for point in trajectory.points:
                    goal=dict(values);goal.update(zip(trajectory.joint_names,point.positions))
                    steps=max(1,math.ceil(max(abs(goal[k]-values[k]) for k in trajectory.joint_names)/math.radians(1)))
                    for index in range(1,steps+1):
                        js=copy.deepcopy(state)
                        js.position=[values[k]+(goal[k]-values[k])*index/steps for k in state.name]
                        check=GetStateValidity.Request();check.robot_state.joint_state=js;check.robot_state.is_diff=False
                        check.robot_state.attached_collision_objects=attachments
                        response=wait(validity.call_async(check),5.);checked_points+=1
                        if not response.valid:
                            raise RuntimeError('full-state path collision in '+phase+': '+str([(c.contact_body_1,c.contact_body_2) for c in response.contacts]))
                    values=goal
            values = dict(zip(state.name, state.position))
            values.update(zip(trajectory.joint_names, trajectory.points[-1].positions))
            state.position = [values[name] for name in state.name]
            if not all(math.isfinite(v) for v in state.position):
                raise RuntimeError("nonfinite planned endpoint")
            report.append({"phase": phase, "trajectory_points": len(trajectory.points),
                           "cartesian_fraction": fraction})
            if request.get("include_trajectories") is True:
                report[-1]["joint_names"] = list(trajectory.joint_names)
                report[-1]["positions_rad"] = [list(p.positions) for p in trajectory.points]
                report[-1]['time_from_start_s']=[p.time_from_start.sec+p.time_from_start.nanosec*1e-9 for p in trajectory.points]

        for waypoint in waypoints:
            valid_start()
            if 'joint_target' in waypoint:
                conditions=Constraints(joint_constraints=[JointConstraint(joint_name=f'joint{i+1}',position=float(v),
                    tolerance_above=.001,tolerance_below=.001,weight=1.) for i,v in enumerate(waypoint['joint_target'])])
                advance(goal_for(conditions),waypoint['phase']);continue
            pose = transform(waypoint["target_matrix"])
            p = Pose()
            p.position.x, p.position.y, p.position.z = map(float, pose[:3, 3])
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(
                float, Rotation.from_matrix(pose[:3, :3]).as_quat())
            if waypoint.get("cartesian") is True:
                if not cartesian.wait_for_service(timeout_sec=3.):
                    raise RuntimeError("Cartesian planning service unavailable")
                path = GetCartesianPath.Request()
                path.header.frame_id = "base_link"
                path.start_state.joint_state = state
                path.start_state.attached_collision_objects=attachments
                path.start_state.is_diff = True
                path.group_name = "arm"
                path.link_name = "tcp_link"
                path.waypoints = [p]
                path.max_step = .005
                path.jump_threshold = 1.5
                path.avoid_collisions = True
                result = wait(cartesian.call_async(path), 10.)
                if result.error_code.val != 1 or result.fraction < .999:
                    raise RuntimeError("Cartesian path incomplete/colliding; fraction="+str(result.fraction))
                advance(result.solution.joint_trajectory, waypoint["phase"], result.fraction)
                continue
            position = PositionConstraint()
            position.header.frame_id = "base_link"
            position.link_name = "tcp_link"
            position.weight = 1.
            position.constraint_region = BoundingVolume(
                primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[.002])], primitive_poses=[p])
            orientation = OrientationConstraint()
            orientation.header.frame_id = "base_link"
            orientation.link_name = "tcp_link"
            orientation.orientation = p.orientation
            orientation.absolute_x_axis_tolerance = math.radians(1.)
            orientation.absolute_y_axis_tolerance = math.radians(1.)
            orientation.absolute_z_axis_tolerance = math.radians(1.)
            orientation.weight = 1.
            advance(goal_for(Constraints(position_constraints=[position],
                                         orientation_constraints=[orientation])), waypoint["phase"])
        if request.get("return_to_start") is True:
            valid_start()
            conditions = Constraints(joint_constraints=[JointConstraint(joint_name=name, position=value,
                    tolerance_above=.001, tolerance_below=.001, weight=1.)
                    for name, value in zip(initial.name, initial.position) if name.startswith("joint")])
            advance(goal_for(conditions), "return_to_recorded_start" if 'start_joints_rad' in request else "return_to_synthetic_start")
        valid_start()
        return {"mode": "MOVEIT_PLAN_ONLY", "execution_sent": False,
                "plans": report, "trajectory_points": sum(p["trajectory_points"] for p in report),
                "full_state_collision_points":checked_points,
                "scene_scope": ("official arm/gripper + padded D435i housing + registered mount hull + estimated tabletop; cable/held-object unmodelled" if request.get('require_camera_mount') else
                    "official arm/gripper + padded D435i housing + estimated tabletop; bracket/cable/held-object unmodelled" if request.get('require_camera_housing') else
                    "official arm/gripper plus estimated tabletop; camera/cable/held-object unmodelled" if 'table_plane' in request else
                    "upstream mock arm/gripper; Go2, D435i, floor and held-object scene not commissioned")}
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()
