"""Cuts the field mesh at the height of the 2D lidar: the reference map used for localisation."""
from pathlib import Path
import struct
import numpy as np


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
