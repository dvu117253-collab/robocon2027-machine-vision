#!/usr/bin/env python3
"""Builder Robot: fully automatic. Watches the Transfer Area with its own sensors and builds towers."""
import math,sys
from tr import run
from robot_core import *
W,S_=math.pi,-math.pi/2;SLIDE=.235;REACH=.45;FETCH=.60   # FETCH keeps the chassis clear of the 5 cm barrier at x=-2.96
TILT=math.radians(10)
WAIT=(-2.05,-1.45);PLACE=(-3.5,-1.45)
# Spot centre and heading. The 10 degree skew keeps the wheels off the L1 barrier.
BUILD=[((-2.72,-2.72),S_-TILT),((0.,-2.72),-TILT)]

def colour_ahead(r,xy,size):
    """Red/blue pixel share of the face the camera sees at a lidar-located block."""
    m=r.image
    if m is None:return None
    im=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
    x,y=xy[0]-size/2,xy[1];z=size*.5;dx,dz=x+.06,z-.54;c,s=math.cos(.3),math.sin(.3);fwd,up=c*dx-s*dz,s*dx+c*dz;f=m.width/2/math.tan(.7)
    u,v,h=m.width/2-f*y/fwd,m.height/2-f*up/fwd,f*size*.35/fwd
    a=im[int(max(0,v-h)):int(v+h),int(max(0,u-h)):int(u+h)];
    if m.encoding=='rgb8':a=a[...,::-1]
    if a.size==0:return None
    q=cv2.cvtColor(a.copy(),cv2.COLOR_BGR2HSV);sat=(q[...,1]>110)&(q[...,2]>50);hue=q[...,0];return {'red':float((sat&((hue<12)|(hue>168))).mean()),'blue':float((sat&(hue>95)&(hue<135)).mean())}

def watch(r,want):
    """Wait until a wanted block stands still in the Transfer Area and TR has left it."""
    since=None;last=None
    while True:
        r.spin();r.send(0.,0.);hit=None
        for size in want:
            t=r.locate(PLACE,size,window=.25,axis=W)
            if t:hit=(size,t);break
        c,s=math.cos(r.p[2]),math.sin(r.p[2]);q=r.scan if r.scan is not None else np.zeros((0,2));wx=c*q[:,0]-s*q[:,1]+r.p[0];wy=s*q[:,0]+c*q[:,1]+r.p[1]
        busy=int(((wx<-3.05)&(wx>-4.05)&(wy>-1.2)&(wy<.6)).sum())
        if hit and not busy and last and last[0]==hit[0] and math.dist(last[1],hit[1])<.03:
            since=since or r.now()
            if r.now()-since>.6:return hit
        else:since=None
        last=hit

def to_build(r,spot,yaw,back):
    d=PAD_X+REACH;x,y=spot[0]-d*math.cos(yaw),spot[1]-d*math.sin(yaw);return (x-back*math.cos(yaw),y-back*math.sin(yaw)),(x,y)

def fetch(r,size,low,up):
    r.joints(lift=low,slide=SLIDE,fingers=r.open_for(size));r.fetch_reach(PLACE,size,FETCH,W);r.grab(size);r.joints(lift=up);r.joints(slide=SLIDE)

def go_build(r,k,size,lift_over,lift_rest,pads=0.):
    spot,yaw=BUILD[k];pre,at=to_build(r,spot,yaw,.4);r.acc=(.5,2.)
    r.follow([(-2.45,-1.45)],v=.4,reverse=True)
    if k==1:r.turn(-1.,wmax=1.,direction=1);r.follow([(-2.05,-2.05),(-1.6,-2.2)],v=.5)
    else:r.turn(yaw,wmax=1.,direction=1)
    r.follow([pre],v=.4);r.turn(yaw,wmax=.8);r.joints(lift=max(CARRY,lift_over))
    if size==F.S:
        # Line up on the tower as it really stands with the arm retracted; flip only when the base is still.
        # Swinging the base with the arm out and the block flipped once let it turn in the pads.
        def flip():
            for f in(.35,.7,1.):r.joints(pads=pads*f)
        xy=r.fetch_reach(spot,F.E,REACH,yaw,flip)
    else:r.joints(slide=REACH);xy=r.dock(spot,REACH,yaw)
    r.say('over the spot',at=[round(float(v),3) for v in xy])
    r.joints(lift=lift_rest);r.hold(.5,fingers=r.open_for(size))
    if size==F.S:r.joints(lift=lift_over+.12)
    r.follow([pre],v=.3,reverse=True);r.joints(slide=SLIDE)
    if pads:r.joints(pads=0.)
    r.joints(lift=TRAVEL)

def home(r,k):
    r.acc=(.7,2.5)
    if k==1:r.follow([(-1.7,-2.2),(-2.2,-1.8)],v=.5,reverse=True)
    r.follow([WAIT],v=.5,reverse=(k==0));r.park(WAIT,W,.12)

def main(r):
    r.joints(slide=SLIDE)
    if r.z<.3:climb(r)
    earth,sky=[0] if F.SKY5 else [],[]
    build(r,earth,sky)

def climb(r):
    r.follow([(-4.6,-3.9),(-4.72,2.3),(-4.3,3.35),(-3.5,3.35)],v=.9,timeout=60);r.turn(S_,direction=1)
    r.follow([(-3.5,2.9),(-3.5,.6),(-3.36,-1.0),(-3.36,-1.3)],v=.7);r.say('on Level 1');r.turn(0.);r.follow([WAIT],v=.6);r.park(WAIT,W,.12)

def build(r,earth,sky):
    while len(sky)<len(BUILD):
        r.joints(lift=TRAVEL);want=([F.E] if len(earth)<len(BUILD) else [])+([F.S] if len(sky)<len(earth) else [])
        size,t=watch(r,want)
        if size==F.E:
            k=len(earth);fetch(r,F.E,PAIR,PAIR_UP);r.say('took two Earth Blocks');go_build(r,k,F.E,PAIR_UP,PAIR+.006);earth.append(k);r.say('Earth-Earth placed',spot=k)
        else:
            k=len(sky);c=colour_ahead(r,t,F.S);r.say('camera sees near half of Sky Block',**(c or {}))
            if not c or max(c.values())<.3:raise Failed('Sky Block colour not recognised')
            pads=1.5708 if c['red']>c['blue'] else -1.5708        # bring the red half to the top
            fetch(r,F.S,SKY_LOW,CARRY);go_build(r,k,F.S,.72,.655,pads);sky.append(k);r.say('Sky Block placed, red up',spot=k)
        home(r,k)
    r.say('all towers complete')

if __name__=='__main__':run('robot2',F.BR_START,main)
