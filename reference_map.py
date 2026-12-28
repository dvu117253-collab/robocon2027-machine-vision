#!/usr/bin/env python3
"""Create an explicit CAD-reference occupancy map, not a SLAM result.
The original STL is in world axes after the existing include/collision rotations cancel.
Rasterize actual intersections at the lidar plane. No moving blocks or robot poses are used.
"""
import argparse
import json
from pathlib import Path
import struct
import cv2
import numpy as np
from scipy.ndimage import binary_fill_holes
import yaml

ROOT=Path(__file__).resolve().parent


def read_stl(path):
    raw=Path(path).read_bytes();count=struct.unpack_from('<I',raw,80)[0]
    if len(raw)!=84+50*count:raise ValueError('Expected binary STL of the installed field')
    return np.array([struct.unpack_from('<12fH',raw,84+50*i)[3:12] for i in range(count)]).reshape(-1,3,3)


def sections(triangles,z):
    for tri in triangles:
        points=[]
        for a,b in zip(tri,np.roll(tri,-1,axis=0)):
            if (a[2]-z)*(b[2]-z)<0:
                t=(z-a[2])/(b[2]-a[2]);points.append((a+t*(b-a))[:2])
            elif abs(a[2]-z)<1e-8:points.append(a[:2])
        if len(points)>=2:
            a,b=points[:2]
            if np.linalg.norm(a-b)>1e-8:yield a,b


def build_map(triangles,half=5.525,res=.05,z=.175):
    n=round(2*half/res); edge=np.zeros((n,n),np.uint8)
    to_cell=lambda p:tuple(np.clip(np.floor((np.asarray(p)+half)/res).astype(int),0,n-1))
    seg=list(sections(triangles,z))
    for a,b in seg:cv2.line(edge,to_cell(a),to_cell(b),1,1)
    # Fill closed cross-sections representing solid raised structures. A low rim
    # below the scan plane is intentionally not invented as a laser feature.
    solid=binary_fill_holes(edge.astype(bool))
    # Map frame is the actual field center. Outside this finite map is unknown.
    image=np.where(solid,0,254).astype(np.uint8)
    # A lidar only sees surfaces. If interiors were occupied too, AMCL's likelihood
    # field would score beams ending *inside* a solid as perfect and drift into walls.
    # Unknown interiors (205) are still untraversable: the planner has allow_unknown=false.
    interior=cv2.erode(solid.astype(np.uint8),np.ones((3,3),np.uint8),borderValue=0)>0
    image[interior]=205
    return np.flipud(image),{'segments':len(seg),'occupied_cells':int((solid&~interior).sum()),'interior_unknown_cells':int(interior.sum()),'free_cells':int((~solid).sum()),'resolution_m':res,'lidar_plane_m':z,'source':'static CAD cross-section; not SLAM or measured sensor data'}


def write_map(mesh,out):
    out=Path(out);out.mkdir(parents=True,exist_ok=True);image,stats=build_map(read_stl(mesh))
    if stats['segments']<10 or stats['occupied_cells']<50:raise ValueError('Unexpected static field geometry')
    path=out/'reference_map.pgm'
    if not cv2.imwrite(str(path),image):raise RuntimeError('Cannot write reference PGM')
    meta={'image':path.name,'mode':'trinary','resolution':.05,'origin':[-5.525,-5.525,0.0],'negate':0,'occupied_thresh':.65,'free_thresh':.196}
    (out/'reference_map.yaml').write_text(yaml.safe_dump(meta,sort_keys=False));(out/'reference_map_info.json').write_text(json.dumps(stats,indent=2)+'\n')
    return out/'reference_map.yaml',stats


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,default=ROOT/'maps/reference');p.add_argument('--mesh',type=Path,default=Path.home()/'robocon2027_competition_ws/src/robocon2027_competition_simulator/models/robocon2027_field/meshes/Robocon2027.stl');a=p.parse_args()
    path,stats=write_map(a.mesh,a.out);print(path);print(json.dumps(stats,indent=2))

if __name__=='__main__':main()
