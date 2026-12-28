#!/usr/bin/env python3
"""Join the two match cameras (score overlay already drawn by the referee). Usage: make_match_video.py RUN OUT.mp4"""
import sys
from pathlib import Path
import cv2
import numpy as np
run,out=Path(sys.argv[1]),sys.argv[2];a,b=(cv2.VideoCapture(str(run/f'{n}.mp4')) for n in('wide','l1'))
w=cv2.VideoWriter(out,cv2.VideoWriter_fourcc(*'mp4v'),20,(1920,540))
while True:
    oa,fa=a.read();ob,fb=b.read()
    if not(oa and ob):break
    f=np.hstack([fa,fb]);cv2.putText(f,'2x speed',(1800,24),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),1,cv2.LINE_AA);w.write(f)
w.release();print(out)
