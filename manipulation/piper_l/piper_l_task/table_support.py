"""Model the permanently bolted desktop base/table contact, never moving links."""
import copy
import xml.etree.ElementTree as ET
from pathlib import Path


def fixed_base_is_anchored(urdf):
    robot=ET.parse(urdf).getroot()
    joints=[j for j in robot.findall('joint') if j.find('child').get('link')=='base_link']
    return (len(joints)==1 and joints[0].get('type')=='fixed'
            and joints[0].find('parent').get('link')=='world')



def go2_fixed_links(description):
    """Return only fully fixed, collision-bearing Go2 segments of this scene.

    Never relax arm links against a Go2 segment. Reject partial models.
    """
    robot=ET.fromstring(description)
    observed=[link.get('name') for link in robot.findall('link')
              if (link.get('name') or '').startswith('go2_')]
    if not observed:return ()
    if len(observed)!=len(set(observed)) or len(observed) not in (1,28):
        raise ValueError('partial or duplicate Go2 collision model')
    if len(observed)==1 and observed[0]!='go2_stationary_body_envelope':
        raise ValueError('unexpected single Go2 collision link')
    for name in observed:
        link=robot.find(f"link[@name='{name}']")
        if link.find('collision') is None:
            raise ValueError('Go2 collision link missing geometry: '+name)
        joints=[joint for joint in robot.findall('joint')
                if joint.find('child') is not None
                and joint.find('child').get('link')==name]
        if (len(joints)!=1 or joints[0].get('type')!='fixed'
            or joints[0].find('parent') is None
            or joints[0].find('parent').get('link')!='base_link'):
            raise ValueError('Go2 segment must be fixed to base_link: '+name)
    return tuple(observed)


def go2_body_is_fixed(description):
    return bool(go2_fixed_links(description))


def support_matrix(matrix, entry_factory,table_name='observed_table', *, go2_body_fixed=False,
                   static_scene_obstacles=(), go2_fixed_names=()):
    """Preserve the ACM; exclude only modelled *fixed-fixed* support overlaps.

    A coarse cube uncertainty cylinder can slightly overlap the conservatively
    padded, FIXED Go2 chassis. This overlap cannot change along any arm path.
    Only that named static pair is exempted; arm, gripper, camera and any
    other moving link remain collision-tested against BOTH objects.
    """
    allowed={'no_contact_cube_envelope','no_contact_target'}
    if (not isinstance(static_scene_obstacles,(tuple,list))
        or any(x not in allowed for x in static_scene_obstacles)
        or len(set(static_scene_obstacles))!=len(static_scene_obstacles)):
        raise ValueError('only named stationary target collision pairs are permitted')
    if static_scene_obstacles and not go2_body_fixed:
        raise ValueError('stationary target exemption requires verified fixed Go2 body')
    if table_name not in ('observed_table','grasp_table'):raise ValueError('known fixed desktop support only')
    result=copy.deepcopy(matrix)
    names=result.entry_names;rows=result.entry_values
    if len(names)!=len(set(names)) or len(rows)!=len(names) or any(len(r.enabled)!=len(names) for r in rows):
        raise ValueError('invalid existing collision matrix')
    extra=(tuple(go2_fixed_names) if go2_fixed_names else ('go2_stationary_body_envelope',)) if go2_body_fixed else ()
    for name in ('base_link',table_name)+extra+tuple(static_scene_obstacles):
        if name in names:continue
        for row in rows:row.enabled.append(False)
        names.append(name);row=entry_factory();row.enabled=[False]*len(names);rows.append(row)
    i,j=names.index('base_link'),names.index(table_name)
    rows[i].enabled[j]=rows[j].enabled[i]=True
    if go2_body_fixed:
        for fixed_name in extra:
            k=names.index(fixed_name)
            rows[k].enabled[j]=rows[j].enabled[k]=True
            for name in static_scene_obstacles:
                c=names.index(name)
                rows[c].enabled[k]=rows[k].enabled[c]=True
    return result


def apply_fixed_table_support(node,wait,apply_client,table_name='observed_table', *,
                              static_scene_obstacles=()):
    # The physical arm base is bolted to its stationary installation.
    # A depth-fit plane can intersect the fixed foot at its support surface;
    # this is not permission for link1 or any other moving body to touch it.
    root=Path(__file__).resolve().parents[1]
    if not fixed_base_is_anchored(root/'vendor/piper_l_description.urdf'):
        raise ValueError('fixed desktop root model required for support contact')
    from moveit_msgs.srv import GetPlanningScene,ApplyPlanningScene
    from moveit_msgs.msg import PlanningSceneComponents,AllowedCollisionEntry
    get=node.create_client(GetPlanningScene,'/piper_l/get_planning_scene')
    if not get.wait_for_service(timeout_sec=3.):raise RuntimeError('cannot preserve current collision matrix')
    request=GetPlanningScene.Request()
    request.components.components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    current=wait(get.call_async(request)).scene.allowed_collision_matrix
    update=ApplyPlanningScene.Request();update.scene.is_diff=True
    # Verify the exact collision link in the active MoveIt robot model.
    from rcl_interfaces.srv import GetParameters
    params=node.create_client(
        GetParameters,'/piper_l/move_group/get_parameters'
    )
    if not params.wait_for_service(timeout_sec=3.):
        raise RuntimeError('cannot verify active robot collision model')
    response=wait(params.call_async(
        GetParameters.Request(names=['robot_description'])
    ))
    if not response.values or not response.values[0].string_value:
        raise RuntimeError('active MoveIt robot_description unavailable')
    fixed_go2_links=go2_fixed_links(response.values[0].string_value)
    fixed_go2=bool(fixed_go2_links)
    update.scene.allowed_collision_matrix=support_matrix(
        current,AllowedCollisionEntry,table_name,
        go2_body_fixed=fixed_go2,go2_fixed_names=fixed_go2_links,
        static_scene_obstacles=tuple(static_scene_obstacles) if fixed_go2 else ()
    )
    if not wait(apply_client.call_async(update)).success:
        raise RuntimeError('fixed table support contact was not applied')
