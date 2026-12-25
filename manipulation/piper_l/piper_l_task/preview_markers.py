"""Illustrative scene only: markers are NOT physics/collision objects."""
import math


def scene_markers(label,stamp):
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Point
    output=MarkerArray()
    def marker(kind,position,scale,color):
        m=Marker()
        m.header.frame_id='base_link';m.header.stamp=stamp
        m.ns='OFFLINE_ILLUSTRATION';m.id=len(output.markers)
        m.type=kind;m.action=Marker.ADD;m.pose.orientation.w=1.
        m.pose.position.x,m.pose.position.y,m.pose.position.z=position
        m.scale.x,m.scale.y,m.scale.z=scale
        m.color.r,m.color.g,m.color.b,m.color.a=color
        output.markers.append(m)
        return m
    text=marker(Marker.TEXT_VIEW_FACING,(.10,0.,.95),(.02,.02,.035),(.15,.20,.30,1.))
    text.text='PiPER-L | PLANNED MOTION / NO CONTACT PHYSICS\n'+label
    marker(Marker.CUBE,(.15,0.,-.025),(1.25,1.25,.015),(.76,.80,.86,.45))
    # Visual basket matches the synthetic release TCP region, not a measured bin.
    marker(Marker.CUBE,(.35,0.,.045),(.18,.18,.012),(.95,.7,.05,.7))
    for x,y,sx,sy in ((.26,0.,.012,.18),(.44,0.,.012,.18),(.35,-.09,.18,.012),(.35,.09,.18,.012)):
        marker(Marker.CUBE,(x,y,.08),(sx,sy,.07),(.95,.7,.05,.55))
    if label.startswith('yellow_cube'):
        marker(Marker.CUBE,(.28,-.26,.055),(.05,.05,.05),(1.,.78,.03,1.))
    elif label.startswith('zucchini'):
        marker(Marker.SPHERE,(.28,-.26,.06),(.15,.04,.04),(.25,.65,.15,1.))
    elif label.startswith('bowl'):
        marker(Marker.CYLINDER,(.28,-.26,.055),(.12,.12,.05),(.85,.88,.94,.45))
        rim=marker(Marker.LINE_STRIP,(0.,0.,0.),(.004,0.,0.),(.95,.97,1.,1.))
        rim.points=[Point(x=.28+.06*math.cos(a*math.pi/24),y=-.26+.06*math.sin(a*math.pi/24),z=.08)
                    for a in range(49)]
    # Fixed IDs can change shape between classes; clear stale slots explicitly.
    for i in range(len(output.markers),12):
        m=Marker();m.ns='OFFLINE_ILLUSTRATION';m.id=i;m.action=Marker.DELETE
        output.markers.append(m)
    return output
