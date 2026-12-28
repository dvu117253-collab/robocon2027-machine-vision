#!/usr/bin/env python3
"""Transporter Robot: Storage / Ground Shared Area -> Transfer Area. Never talks to BR (rule 11.11)."""
import math,sys
from robot_core import *
SLIDE=.235;N,S_,W=math.pi/2,-math.pi/2,math.pi
DROP=(-3.5,-1.45);SPIN_Y=3.55

def deliver(r,size,low):
    """From behind the ramp foot, facing it: climb, release inside the Transfer Area, back down."""
    r.acc=(.5,2.);r.follow([(-3.5,2.95),(-3.5,DROP[1]+PAD_X+SLIDE)],v=.55,tol=.02);r.say('on Transfer Area',size=size)
    r.joints(lift=low+.008);r.hold(.5,fingers=r.open_for(size));r.say('released',size=size)
    r.acc=(.7,2.5);r.follow([(-3.5,DROP[1]+PAD_X+SLIDE+.35)],v=.3,reverse=True);r.act['lift'].publish(Float64MultiArray(data=[max(low,TRAVEL)]))
    r.follow([(-3.5,3.2)],v=.8,reverse=True)

def earth(r,col):
    x,y=F.COLUMNS[col];r.follow([(x,SPIN_Y)],v=.6,guard=.5) if math.dist(r.p[:2],(x,SPIN_Y))>.12 else None
    r.park((x,SPIN_Y),N,-.25);r.joints(lift=PAIR,slide=SLIDE,fingers=r.open_for(F.E));xy=r.approach((x,y),F.E,SLIDE,N)
    f=r.grab(F.E);r.joints(lift=PAIR_UP);r.say('two Earth Blocks lifted',column=col,fingers=f,seen=[float(v) for v in xy])
    r.acc=(.5,2.);r.follow([(x,SPIN_Y)],v=.4,reverse=True);r.turn(S_,wmax=1.,direction=1);deliver(r,F.E,PAIR)

def sky(r,i):
    x,y,_=F.SKY[i];r.turn(W,direction=-1);r.follow([(-4.72,3.1),(-4.72,-3.7),(-4.1,y),(-1.5,y)],v=1.2,guard=.6)
    r.turn(0.);r.joints(lift=SKY_LOW,slide=SLIDE,fingers=r.open_for(F.S));r.approach((x,y),F.S,SLIDE,0.)
    f=r.grab(F.S);r.joints(lift=CARRY);r.say('Sky Block lifted',index=i,fingers=f)
    r.follow([(-1.4,y)],v=.4,reverse=True);r.turn(W);r.acc=(.7,2.5);r.follow([(-4.1,y),(-4.72,-3.6),(-4.72,3.35),(-3.5,3.35)],v=1.2,guard=.6);r.turn(S_,direction=1);deliver(r,F.S,SKY_LOW)

def main(r):
    r.joints(slide=SLIDE)
    if r.p[1]<2.:to_storage(r)
    trips(r)

def to_storage(r):
    wait=r.now()+2.5                                   # BR leaves first through the same corridor
    while r.now()<wait:r.spin();r.send(0,0)
    r.follow([(-4.85,-3.9),(-4.72,1.6)],v=.9,guard=.7,timeout=60)
    r.wait_clear((-5.2,-2.7,2.8,4.3));r.say('ramp foot is clear')      # BR turns there on its way up
    r.follow([(-4.72,2.6),(-4.3,SPIN_Y),(F.COLUMNS[0][0],SPIN_Y)],v=.9,guard=.5)

def trips(r):
    plan=[(earth,0),(sky,5),(earth,1),(earth,2),(earth,3)]
    for k,(job,i) in enumerate(plan):
        if r.now()-r.t0>150:break
        job(r,i)
        if k+1<len(plan) and plan[k+1][0] is earth:r.follow([(-3.5,SPIN_Y)],v=.6,reverse=True) if r.p[1]<SPIN_Y-.1 else None
    r.say('no time for another trip')

def run(ns,start,program):
    rclpy.init();r=Robot(ns,start,sys.argv[1]);code=0
    try:
        while not r.started or r.now()<=0:r.spin()
        r.t0=r.now();r.say('start');program(r)
    except KeyboardInterrupt:pass
    except Failed as e:r.say('FAILED '+str(e));code=1
    try:
        r.stop()
        while True:r.spin();r.send(0.,0.)
    except (KeyboardInterrupt,Exception):pass
    raise SystemExit(code)

if __name__=='__main__':run('robot1',F.TR_START,main)
