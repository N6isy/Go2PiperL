"""D1 held-object HSV/ROI/component evidence; never controls hardware."""
from pathlib import Path
import cv2
import numpy as np
import yaml

def component(color,expected_pixel,target):
    if target not in ('yellow_cube','zucchini'):raise ValueError('D1 has no held-color rule for this class')
    path=Path(__file__).resolve().parents[2]/'src/d1_manipulation/config/perception_adapter.yaml'
    p=yaml.safe_load(path.read_text())['d1_detect_target']['ros__parameters']
    prefix='yellow' if target=='yellow_cube' else 'green'
    h,w=color.shape[:2];u,v=np.rint(expected_pixel).astype(int)
    u=int(np.clip(u,0,w-1));v=int(np.clip(v,0,h-1))
    yy,xx=np.ogrid[:h,:w];roi=(xx-u)**2+(yy-v)**2<=p['held_verify_roi_radius_px']**2
    mask=cv2.inRange(cv2.cvtColor(color,cv2.COLOR_BGR2HSV),np.array(p[prefix+'_hsv_lower'],np.uint8),np.array(p[prefix+'_hsv_upper'],np.uint8))
    mask[~roi]=0;kernel=np.ones((5,5),np.uint8)
    mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,kernel);mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,kernel)
    count,_,stats,_=cv2.connectedComponentsWithStats(mask)
    minimum=p['held_verify_green_min_area_px'] if prefix=='green' else p['held_verify_min_area_px']
    if count<2:return dict(accepted=False,area_px=0,minimum_px=minimum,bbox=None)
    x,y,bw,bh,area=map(int,stats[1+int(np.argmax(stats[1:,cv2.CC_STAT_AREA]))])
    return dict(accepted=area>=minimum,area_px=area,minimum_px=minimum,bbox=[x,y,x+bw,y+bh])
