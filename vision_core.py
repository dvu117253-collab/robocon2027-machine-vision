"""Color + registered depth detection; no simulator object positions used."""
import math
from dataclasses import dataclass
import cv2
import numpy as np

@dataclass(frozen=True)
class Detection:
    color:str
    uv:tuple
    surface_xyz:tuple
    bbox:tuple
    valid_depth_pixels:int
    area:int


def depth_edges(depth_m):
    """True where neighbouring pixels belong to different surfaces.

    Colour alone merges a target with any same-coloured object that touches it in
    the image. The threshold grows with range^2, as grazing surfaces do.
    """
    d=np.where(np.isfinite(depth_m),depth_m,100.).astype(np.float32);kernel=np.ones((3,3),np.uint8)
    return cv2.dilate(d,kernel)-cv2.erode(d,kernel)>.04+.015*np.minimum(d,8.)**2


def detect_blocks(bgr,depth_m,k,colors=('red','blue','yellow')):
    if bgr.ndim!=3 or bgr.shape[:2]!=depth_m.shape:raise ValueError('RGB/depth must be registered and same resolution')
    fx,fy,cx,cy=float(k[0]),float(k[4]),float(k[2]),float(k[5])
    if not all(math.isfinite(x) for x in (fx,fy,cx,cy)) or min(fx,fy)<=0:raise ValueError('Invalid camera intrinsics')
    hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV); out=[]; edges=depth_edges(depth_m)
    ranges={'red':[((0,120,70),(12,255,255)),((170,120,70),(179,255,255))],
            'blue':[((95,120,55),(135,255,255))], 'yellow':[((18,120,70),(38,255,255))]}
    for color in colors:
        mask=np.zeros(depth_m.shape,np.uint8)
        for lo,hi in ranges[color]:mask|=cv2.inRange(hsv,np.array(lo),np.array(hi))
        mask[edges]=0
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        count,labels,stats,centers=cv2.connectedComponentsWithStats(mask)
        for i in range(1,count):
            x,y,w,h,area=map(int,stats[i]);u,v=centers[i]
            if area<70 or not .4<=w/max(h,1)<=2.5 or area/(w*h)<.52:continue
            pixels=labels==i
            valid=pixels & np.isfinite(depth_m) & (depth_m>=.10) & (depth_m<=7.9)
            if int(valid.sum())<max(20,int(.45*area)):continue
            z=float(np.median(depth_m[valid])); actual_width=w*z/fx; actual_height=h*z/fy
            # Reject large red arena surfaces and thin line markings; perspective tolerance.
            if not (.075<=actual_width<=.48 and .065<=actual_height<=.50):continue
            xyz=((u-cx)*z/fx,(v-cy)*z/fy,z)
            out.append(Detection(color,(float(u),float(v)),tuple(map(float,xyz)),(x,y,w,h),int(valid.sum()),area))
    return sorted(out,key=lambda d:(d.surface_xyz[2],-d.area))


def block_center_from_surface(surface_base, size=.20, sensor_xy=(-.06,0.)):
    """Approx. center: front visible surface + half size along viewing ray in XY.
    The camera must see a near-vertical face; this is not a 6-DoF pose estimator.
    """
    x,y,z=surface_base; dx,dy=x-sensor_xy[0],y-sensor_xy[1];r=math.hypot(dx,dy)
    if r<.05:raise ValueError('Target too close to estimate center')
    return (x+.5*size*dx/r,y+.5*size*dy/r,z)
