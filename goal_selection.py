"""Choose conservative reachable test goals from an actual ROS occupancy grid."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt, label


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def choose_goal(grid, pose_xy, *, near=0.8, far=2.0, clearance=0.58,
                previous=(), explore=False, allowed=None, diagnostics=None):
    """Return (map_x,map_y,yaw) or None; never target occupied/unknown cells.

    An initial pose near the map edge may lack full clearance. First require
    connectivity in measured free space, then choose the nearest safe region.
    Nav2 still has to validate a path and the live collision monitor remains
    authoritative. 'allowed' optionally masks goals (e.g. simulator floor).
    """
    details = diagnostics if diagnostics is not None else {}
    details.clear()
    w,h,res = grid.info.width,grid.info.height,grid.info.resolution
    if w <= 0 or h <= 0 or res <= 0 or len(grid.data) != w*h:
        details['reason'] = 'invalid_grid'
        return None
    a = np.asarray(grid.data,dtype=np.int16).reshape(h,w)
    free = (a >= 0) & (a <= 20)
    # Map boundaries and unknown cells are not traversable. Subtract half a
    # cell to measure clearance conservatively to the nearest cell edge.
    distance = np.maximum(0., distance_transform_edt(np.pad(free,1))[1:-1,1:-1]*res - .5*res)
    safe = free & (distance >= clearance)
    details.update(free_cells=int(free.sum()), safe_cells=int(safe.sum()),
                   max_clearance_m=round(float(distance.max()), 3),
                   required_clearance_m=clearance)
    if not safe.any():
        details['reason'] = 'no_cell_with_required_clearance'
        return None
    iy,ix=np.indices((h,w))
    ox,oy=grid.info.origin.position.x,grid.info.origin.position.y
    angle=yaw_of(grid.info.origin.orientation)
    ca,sa=math.cos(angle),math.sin(angle)
    lx,ly=(ix+.5)*res,(iy+.5)*res
    x=ox+ca*lx-sa*ly; y=oy+sa*lx+ca*ly
    dx,dy=x-pose_xy[0],y-pose_xy[1]
    dist=np.hypot(dx,dy)
    px,py=pose_xy[0]-ox,pose_xy[1]-oy
    col=math.floor((ca*px+sa*py)/res)
    row=math.floor((-sa*px+ca*py)/res)
    if 0 <= row < h and 0 <= col < w and a[row,col] > 20:
        details['reason']='robot_in_occupied_cell'
        return None
    # Use the actual start cell if free, otherwise snap only within a small
    # localization/grid rounding tolerance, never 0.85 m across a wall.
    if not (0 <= row < h and 0 <= col < w and free[row,col]):
        row,col=np.unravel_index(int(np.argmin(np.where(free,dist,np.inf))),free.shape)
        if dist[row,col] > 2*res:
            details['reason']='robot_not_near_observed_free_space'
            return None
    free_components,_=label(free)
    connected=safe & (free_components==free_components[row,col])
    if not connected.any():
        details['reason']='no_safe_cell_in_robot_free_component'
        return None
    components,_=label(connected)
    sr,sc=np.unravel_index(int(np.argmin(np.where(connected,dist,np.inf))),safe.shape)
    if dist[sr,sc] > .85:
        details['reason']='nearest_safe_cell_too_far'
        return None
    candidate=connected & (components==components[sr,sc]) & (dist>=near) & (dist<=far)
    if allowed is not None:
        candidate &= allowed(x,y)
    for prev_x,prev_y in previous:
        candidate &= np.hypot(x-prev_x,y-prev_y)>.55
    details['candidate_cells']=int(candidate.sum())
    if not candidate.any():
        details['reason']='no_reachable_candidate_in_goal_distance_band'
        return None
    score=np.minimum(distance,1.5)+0.3*dist
    if explore and np.any(a<0):
        to_unknown=distance_transform_edt(a>=0)*res
        score += 1.2*np.exp(-((to_unknown-.9)/.6)**2)
    idx=int(np.argmax(np.where(candidate,score,-np.inf)))
    r,c=np.unravel_index(idx,candidate.shape)
    tx,ty=float(x[r,c]),float(y[r,c])
    details['reason']='selected'
    details['goal_clearance_m']=round(float(distance[r,c]),3)
    return tx,ty,math.atan2(ty-pose_xy[1],tx-pose_xy[0])
