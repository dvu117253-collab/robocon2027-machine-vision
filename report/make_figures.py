#!/usr/bin/env python3
"""Rebuild report figures from recorded runs. Usage: make_figures.py BEFORE_RUN AFTER_RUN"""
import csv,sys
from pathlib import Path
import cv2
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'report/figures';sys.path.insert(0,str(ROOT))
from reference_map import read_stl,build_map
before,after=map(Path,sys.argv[1:3])
plt.rcParams.update({'font.size':10,'font.family':'DejaVu Sans','axes.spines.top':False,'axes.spines.right':False})

def rows(p):return list(csv.DictReader(open(p)))
def frame(run,name,t):
    """Frame whose simulation time is t (videos run at 10 frames per simulated second)."""
    c=cv2.VideoCapture(str(run/f'evidence/{name}.mp4'));end=float((rows(run/'evidence/ground_truth.csv') or rows(run/'evidence/vision.csv'))[-1]['sim_time']);n=int(c.get(7));c.set(1,int(np.clip(n-(end-t)*10,0,n-1)));ok,f=c.read();assert ok;return f

# 1. same task phase before and after the vision fix
a,b=frame(before,'robot_view',float(rows(before/'evidence/vision.csv')[-1]['sim_time'])),None
al=[r for r in rows(after/'evidence/vision.csv') if r['color']=='red' and abs(float(r['x_base'])-.96)<.02 and abs(float(r['y_base']))<.01 and float(r['z_base'])<.2]
b=frame(after,'robot_view',float(al[0]['sim_time']))
cv2.imwrite(str(OUT/'vision_before_after.png'),cv2.hconcat([a,np.full((a.shape[0],12,3),255,np.uint8),b]))
# 2. mission storyboard; times from block height and motion
g=rows(after/'evidence/ground_truth.csv');B=np.array([[float(r[k]) for k in('sim_time','x','y','z')] for r in g if r['object']=='mission_red_block']);R=np.array([[float(r[k]) for k in('sim_time','x','y')] for r in g if r['object']=='robot1'])
t0=R[np.flatnonzero(R[:,2]>R[0,2]+.02)[0],0];up=B[np.flatnonzero(B[:,3]>.3)[0],0];down=B[np.flatnonzero(B[:,3]>.3)[-1],0]
tiles=[]
for t in (t0,up-8,up+.5,(up+down)/2-2,down-.3,B[-1,0]-.5):tiles.append(cv2.resize(frame(after,'overview',t)[:430],(640,287)))
gap=np.full((287,6,3),255,np.uint8);line=lambda x:cv2.hconcat([x[0],gap,x[1],gap,x[2]])
top,bot=line(tiles[:3]),line(tiles[3:]);cv2.imwrite(str(OUT/'storyboard.png'),cv2.vconcat([top,np.full((6,top.shape[1],3),255,np.uint8),bot]))
# 3. localization likelihood, filled vs surface-only map
im,_=build_map(read_stl(Path.home()/'robocon2027_competition_ws/src/robocon2027_competition_simulator/models/robocon2027_field/meshes/Robocon2027.stl'));m=np.flipud(im);solid=m!=254;surf=m==0
c=lambda v:np.floor((v+5.525)/.05).astype(int);p=np.array([-4.43,-4.07]);hits=[]
for an in np.linspace(-np.pi,np.pi,720,endpoint=False):
    r=np.arange(.1,12,.01);x,y=p[0]+r*np.cos(an),p[1]+r*np.sin(an);i,j=c(x),c(y);ok=(i>=0)&(i<221)&(j>=0)&(j<221);k=np.flatnonzero(ok&solid[np.clip(j,0,220),np.clip(i,0,220)])
    if len(k):hits.append((x[k[0]],y[k[0]]))
hits=np.array(hits);off=np.linspace(-.4,.4,41);fig,ax=plt.subplots(1,2,figsize=(9,3.4))
for o,l,col in((solid,'Tô kín vật đặc (cũ)','#c2410c'),(surf,'Chỉ biên bề mặt (mới)','#1d4ed8')):
    d=cv2.distanceTransform((~o).astype(np.uint8),cv2.DIST_L2,5)*.05;ax[1].plot(off*100,[np.exp(-d[np.clip(c(hits[:,1]+e),0,220),np.clip(c(hits[:,0]+e),0,220)]**2/.08).mean() for e in off],label=l,color=col,lw=2)
ax[1].set(xlabel='Dịch pose theo cả x và y (cm)',ylabel='Điểm khớp trung bình',ylim=(0,1.08));ax[1].legend(frameon=False,loc='lower center')
ax[0].imshow(m,cmap='gray',origin='lower',extent=[-5.525,5.525]*2,vmin=0,vmax=254);ax[0].plot(*hits.T,'.',ms=3,color='#c2410c');ax[0].plot(*p,'o',color='#1d4ed8');ax[0].set(xlabel='x (m)',ylabel='y (m)');fig.tight_layout();fig.savefig(OUT/'map_likelihood.png',dpi=180);plt.close()
# 4. trajectory and localization error in the successful run
P=np.array([[float(v) for v in r.values()] for r in rows(after/'pose_estimates.csv')]);gx,gy=np.interp(P[:,0],R[:,0],R[:,1]),np.interp(P[:,0],R[:,0],R[:,2]);T=P[:,0]-P[0,0]
fig,ax=plt.subplots(1,2,figsize=(9,3.4));ax[0].plot(gx,gy,color='#111827',lw=2.5,label='Ground truth');ax[0].plot(P[:,1],P[:,2],color='#1d4ed8',lw=1.2,label='AMCL');ax[0].plot(P[:,4],P[:,5],color='#c2410c',lw=1.2,label='EKF encoder + IMU');ax[0].plot(*B[0,1:3],'s',ms=9,color='#dc2626');ax[0].plot(-1.55,-4.25,'s',ms=9,color='#16a34a');ax[0].annotate('Khối',B[0,1:3],xytext=(0,9),textcoords='offset points',ha='center');ax[0].annotate('Pad',(-1.55,-4.25),xytext=(0,9),textcoords='offset points',ha='center');ax[0].set(xlabel='x (m)',ylabel='y (m)',aspect='equal');ax[0].legend(frameon=False,loc='lower right',fontsize=8)
ax[1].plot(T,100*np.hypot(P[:,1]-gx,P[:,2]-gy),color='#1d4ed8',label='AMCL');ax[1].plot(T,100*np.hypot(P[:,4]-gx,P[:,5]-gy),color='#c2410c',label='EKF encoder + IMU');ax[1].set(xlabel='Thời gian (s)',ylabel='Sai số vị trí (cm)',ylim=(0,None));ax[1].legend(frameon=False);fig.tight_layout();fig.savefig(OUT/'localization.png',dpi=180)
