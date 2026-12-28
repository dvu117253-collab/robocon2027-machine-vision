#!/usr/bin/env python3
"""Join spectator and robot-camera recordings. Usage: make_video.py RUN OUT.mp4"""
import csv,sys
from pathlib import Path
import cv2
import numpy as np
run,out=Path(sys.argv[1]),sys.argv[2]
a,b=(cv2.VideoCapture(str(run/f'evidence/{n}.mp4')) for n in ('overview','robot_view'));na,nb=int(a.get(7)),int(b.get(7))
g=[r for r in csv.DictReader(open(run/'evidence/ground_truth.csv')) if r['object']=='robot1'];end=float(g[-1]['sim_time']);move=next(float(r['sim_time']) for r in g if abs(float(r['y'])-float(g[0]['y']))>.01)
start=max(0,min(na,nb)-int((end-move+2)*10));offset=na-nb  # both recordings stop together
w=cv2.VideoWriter(out,cv2.VideoWriter_fourcc(*'mp4v'),20,(1680,540))
a.set(1,max(0,start+max(0,offset)));b.set(1,max(0,start+max(0,-offset)))
while True:
    oa,fa=a.read();ob,fb=b.read()
    if not (oa and ob):break
    f=np.hstack([fa,cv2.resize(fb,(720,540))]);cv2.putText(f,'2x speed | spectator (left), robot RGB-D detections (right)',(12,24),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),1,cv2.LINE_AA);w.write(f)
w.release();print(out)
