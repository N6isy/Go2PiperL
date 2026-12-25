"""RGB hypothesis comparison for a rigid wrist camera and held cube.

Tracking may use a clipped foreground mask; it never re-estimates grasp
geometry from that mask. An indistinguishable static-table hypothesis fails.
"""
import math


def box(value):
    if len(value)!=4 or not all(math.isfinite(x) for x in value):raise ValueError('finite RGB box required')
    x0,y0,x1,y1=map(float,value)
    if x1-x0<10 or y1-y0<10:raise ValueError('tracked target too small')
    return x0,y0,x1,y1


def iou(a,b):
    a,b=box(a),box(b)
    inter=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    aa=(a[2]-a[0])*(a[3]-a[1]);bb=(b[2]-b[0])*(b[3]-b[1])
    return inter/(aa+bb-inter)


def assess(reference,observed,static_prediction):
    a,b,c=map(box,(reference,observed,static_prediction))
    def center(x):return ((x[0]+x[2])/2,(x[1]+x[3])/2)
    ac,bc=center(a),center(b);diag=math.hypot(a[2]-a[0],a[3]-a[1])
    drift=math.hypot(ac[0]-bc[0],ac[1]-bc[1])/diag
    ratio=((b[2]-b[0])*(b[3]-b[1]))/((a[2]-a[0])*(a[3]-a[1]))
    rigid,static,separation=iou(a,b),iou(c,b),iou(a,c)
    passed=(rigid>=.55 and drift<=.15 and .65<=ratio<=1.5 and rigid-static>=.15 and separation<=.55)
    return dict(object_follow_verified=bool(passed),method='wrist_rgb_rigid_vs_static_table_hypotheses',
        rigid_iou=rigid,static_table_iou=static,hypothesis_overlap=separation,
        normalized_center_drift=drift,area_ratio=ratio,
        reason=None if passed else 'target missing/slipped, appearance changed or static/held hypotheses ambiguous')
