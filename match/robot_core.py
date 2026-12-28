"""Shared robot layer: sensing, localisation, driving, gripper. Uses only on-board sensors.

Pose = wheel distance + gyro yaw + IMU pitch, corrected by matching the lidar scan to
the CAD section of the level the robot stands on (ground or L1).
"""
import json,math,sys,time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image,Imu,JointState,LaserScan
from std_msgs.msg import Empty,Float64MultiArray
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT/'match')]
import field as F
from reference_map import read_stl,sections
MESH=Path.home()/'robocon2027_competition_ws/src/robocon2027_competition_simulator/models/robocon2027_field/meshes/Robocon2027.stl'
LIDAR_Z=.175;ICR=.14;RES=.02;HALF=5.8
PAD_X=.32                      # pad centre ahead of base at slide 0
PAIR=.14;PAIR_UP=.34            # two stacked Earth Blocks: fingers 29 cm up on the lower one, upper jaws 42 cm up on the other
SKY_LOW=-.05                   # Sky Block grip: carriage just below and upper jaws just above the lidar plane
CARRY=.17;TRAVEL=.12           # lift positions; pad height above floor is .15+lift
wrap=lambda a:math.atan2(math.sin(a),math.cos(a))

def surface_field(z):
    n=round(2*HALF/RES);im=np.ones((n,n),np.uint8);c=lambda p:tuple(int(v) for v in np.floor((np.asarray(p)+HALF)/RES))
    for a,b in sections(read_stl(MESH),z):cv2.line(im,c(a),c(b),0,1)
    d=cv2.distanceTransform(im,cv2.DIST_L2,5).astype(np.float32)*RES;gy,gx=np.gradient(d,RES);return d,gx,gy

class Failed(RuntimeError):pass

class Robot:
    def __init__(self,ns,start,log):
        self.ns=ns;self.n=Node(ns+'_program',parameter_overrides=[Parameter('use_sim_time',value=True)]);self.p=np.array(start,float);self.z=F.level_z(start);self.pitch=0.;self.sloped=False
        self.maps={0:surface_field(LIDAR_Z),1:surface_field(F.L1+LIDAR_Z)};self.log=open(log,'w');self.t0=None;self.joint={};self.scan=None;self.image=None;self.odom=None;self.w=0.;self.v=0.;self.cmd=[0.,0.];self.fit=(0,0.);self.started=False;self.imu_t=None;self.yaw_gyro=float(start[2]);self.last_sent=0.
        s=lambda t,topic,f:self.n.create_subscription(t,topic,f,qos_profile_sensor_data);g=f'/{ns}/'
        self.subs=[s(JointState,g+'joint_states',self.on_joint),s(Odometry,g+'diff_drive_controller/odom',self.on_odom),s(Imu,g+'imu',self.on_imu),s(LaserScan,g+'scan',self.on_scan),s(Image,g+'rgbd/image',lambda m:setattr(self,'image',m)),self.n.create_subscription(Empty,'/match/start',lambda m:setattr(self,'started',True),10)]
        self.pub=self.n.create_publisher(TwistStamped,g+'diff_drive_controller/cmd_vel',5)
        self.act={k:self.n.create_publisher(Float64MultiArray,g+c+'/commands',5) for k,c in (('lift','lift_position_controller'),('slide','gripper_slide_controller'),('fingers','gripper_position_controller'),('pads','pad_controller'),('upper','upper_controller'))}
        self.names={'lift':['lift_joint'],'slide':['gripper_slide_joint'],'fingers':['left_finger_joint','right_finger_joint'],'pads':['left_pad_joint','right_pad_joint'],'upper':['left_upper_joint','right_upper_joint']}
    # --- sensing -------------------------------------------------------------
    def now(self):return self.n.get_clock().now().nanoseconds*1e-9
    def say(self,text,**k):
        t=0. if self.t0 is None else self.now()-self.t0;print(f'[{t:6.1f}] {self.ns}: {text}',flush=True);self.log.write(json.dumps({'t':round(t,2),'text':text,'pose':[round(float(v),3) for v in self.p],'z':round(self.z,3),**k})+'\n');self.log.flush()
    def on_joint(self,m):
        for n,v in zip(m.name,m.position):self.joint[n.split('/')[-1]]=v
    def on_imu(self,m):
        q=m.orientation;self.pitch=math.asin(max(-1,min(1,2*(q.w*q.y-q.z*q.x))));t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;self.w=m.angular_velocity.z
        if self.imu_t is not None:
            dy=self.w*max(0.,min(.1,t-self.imu_t));y=self.p[2]+dy/2;self.p[0]+=ICR*dy*math.sin(y);self.p[1]-=ICR*dy*math.cos(y);self.p[2]=wrap(self.p[2]+dy)
        self.imu_t=t
        # Pitch passing half the ramp angle means the base is over the ramp foot or crest:
        # an absolute position fix where wheels may have slipped and the lidar cannot match.
        now_sloped=abs(self.pitch)>(.07 if self.sloped else .1)
        if now_sloped!=self.sloped:
            self.sloped=now_sloped
            if -4.1<self.p[0]<-2.9 and abs(math.sin(self.p[2]))>.95:
                foot=abs(self.p[1]-F.RAMP_FOOT_Y)<abs(self.p[1]-F.RAMP_TOP_Y);y=F.RAMP_FOOT_Y if foot else F.RAMP_TOP_Y
                if .12<abs(self.p[1]-y)<1.2:self.say('ramp edge fix',shift=round(y-self.p[1],3));self.p[1]=y
                self.z=0. if foot else F.L1
    def on_odom(self,m):
        q=m.pose.pose;yaw=2*math.atan2(q.orientation.z,q.orientation.w);cur=(q.position.x,q.position.y,yaw);self.v=m.twist.twist.linear.x
        if self.odom is not None:
            a=(yaw+self.odom[2])/2;d=(cur[0]-self.odom[0])*math.cos(a)+(cur[1]-self.odom[1])*math.sin(a);h=d*math.cos(self.pitch)
            self.p[0]+=h*math.cos(self.p[2]);self.p[1]+=h*math.sin(self.p[2]);self.z-=d*math.sin(self.pitch)
        self.odom=cur
    def on_scan(self,m):
        r=np.asarray(m.ranges);a=m.angle_min+np.arange(len(r))*m.angle_increment;ok=np.isfinite(r)&(r>.12)&(r<11.5);self.scan=np.c_[r[ok]*np.cos(a[ok]),r[ok]*np.sin(a[ok])]
        if abs(self.pitch)<.015:
            if self.z<.12:self.z=0.;self.match(0)
            elif self.z>.45:self.z=F.L1;self.match(1)
    def match(self,level):
        d,gx,gy=self.maps[level];pts=self.scan
        if len(pts)<20:return
        x=np.zeros(3);prior=np.diag([1/.03**2,1/.03**2,1/.01**2])
        for _ in range(5):
            th=self.p[2]+x[2];c,s=math.cos(th),math.sin(th);wx=c*pts[:,0]-s*pts[:,1];wy=s*pts[:,0]+c*pts[:,1]
            i=np.floor((wx+self.p[0]+x[0]+HALF)/RES).astype(int);j=np.floor((wy+self.p[1]+x[1]+HALF)/RES).astype(int);ok=(i>=0)&(j>=0)&(i<d.shape[1])&(j<d.shape[0]);i,j=i[ok],j[ok]
            e=d[j,i];use=e<.18
            if use.sum()<15:return
            e=e[use];J=np.c_[gx[j,i][use],gy[j,i][use],gx[j,i][use]*-wy[ok][use]+gy[j,i][use]*wx[ok][use]];w=1/(1+(e/.04)**2)**2/.02**2/8
            dx=np.linalg.solve(J.T@(J*w[:,None])+prior,-(J.T@(w*e))-prior@x);x+=dx
            if np.abs(dx).max()<1e-4:break
        if abs(x[0])<.12 and abs(x[1])<.12 and abs(x[2])<.06:self.p[:2]+=.5*x[:2];self.p[2]=wrap(self.p[2]+.5*x[2])
        self.fit=(int(use.sum()),float(np.hypot(*x[:2])))
    # --- motion --------------------------------------------------------------
    def spin(self):
        rclpy.spin_once(self.n,timeout_sec=.02)
    def send(self,v,w):
        # 30 Hz with acceleration limits, so a carried stack does not topple.
        t=self.now()
        if t-self.last_sent<.03:return
        dt=min(.1,t-self.last_sent);self.last_sent=t;a,b=getattr(self,'acc',(.7,2.5))
        self.cmd[0]+=max(-a*dt,min(a*dt,v-self.cmd[0]));self.cmd[1]+=max(-b*dt,min(b*dt,w-self.cmd[1]))
        m=TwistStamped();m.header.stamp=self.n.get_clock().now().to_msg();m.twist.linear.x=float(self.cmd[0]);m.twist.angular.z=float(self.cmd[1]);self.pub.publish(m)
    def centre(self):
        """Turning centre: the only point that stays put when the base spins, so paths are tracked with it."""
        return self.p[:2]+ICR*np.array([math.cos(self.p[2]),math.sin(self.p[2])])
    def stop(self):
        end=self.now()+3
        while self.now()<end:
            self.spin();self.send(0.,0.)
            if abs(self.v)<.01 and abs(self.w)<.03 and self.cmd==[0.,0.]:return
    def blocked(self,sign,reach):
        """Returns inside the swept path ahead that the CAD map does not explain."""
        if self.scan is None or abs(self.pitch)>.03:return False
        q=self.scan;m=(sign*q[:,0]>.32)&(sign*q[:,0]<.32+reach)&(abs(q[:,1])<.34);q=q[m]
        if len(q)<3:return False
        c,s=math.cos(self.p[2]),math.sin(self.p[2]);d=self.maps[1 if self.z>.3 else 0][0]
        i=np.clip(((c*q[:,0]-s*q[:,1]+self.p[0]+HALF)/RES).astype(int),0,d.shape[1]-1);j=np.clip(((s*q[:,0]+c*q[:,1]+self.p[1]+HALF)/RES).astype(int),0,d.shape[0]-1)
        return int((d[j,i]>.12).sum())>=3
    def occupied(self,x0,x1,y0,y1):
        """Lidar returns inside a world rectangle that should be empty floor."""
        if self.scan is None:return 99
        c,s=math.cos(self.p[2]),math.sin(self.p[2]);q=self.scan;x=c*q[:,0]-s*q[:,1]+self.p[0];y=s*q[:,0]+c*q[:,1]+self.p[1]
        return int(((x>x0)&(x<x1)&(y>y0)&(y<y1)).sum())
    def wait_clear(self,zone,quiet=.4,limit=25):
        since=None;end=self.now()+limit
        while self.now()<end:
            self.spin();self.send(0.,0.)
            if self.occupied(*zone)>2:since=None
            else:
                since=since or self.now()
                if self.now()-since>quiet:return
    def turn(self,yaw,wmax=1.3,tol=.02,direction=0):
        end=self.now()+12;first=True
        while self.now()<end:
            self.spin();e=wrap(yaw-self.p[2])
            if direction and first and e*direction<0:e+=2*math.pi*direction
            if abs(e)<1.5:first=False
            if abs(e)<tol and abs(self.w)<.1:self.stop();return
            self.send(0.,math.copysign(min(wmax,max(.12,2.2*abs(e))),e))
        raise Failed('turn timeout')
    def park(self,at,yaw,ahead,tol=.05,**k):
        """Turn at a point; skidding shifts the base, so drive back onto the line through `at` until it is close."""
        self.turn(yaw,**k);u=np.array([math.cos(yaw),math.sin(yaw)]);side=np.array([-u[1],u[0]])
        for _ in range(3):
            if abs(float((self.p[:2]-at)@side))<tol:return
            self.follow([tuple(np.array(at)+ahead*u)],v=.4,reverse=ahead<0);self.turn(yaw)
    def follow(self,points,v=.6,reverse=False,tol=.03,guard=0.,timeout=40):
        """Track a polyline; the BASE ends on the last point. reverse drives backwards."""
        path=[tuple(self.centre())]+[tuple(q) for q in points];u=np.array(path[-1])-np.array(path[-2]);L=np.linalg.norm(u)
        if L>1e-3:path[-1]=tuple(np.array(path[-1])+(-1 if reverse else 1)*ICR*u/L);k=0;end=self.now()+timeout;sg=-1. if reverse else 1.
        while self.now()<end:
            self.spin();a,b=np.array(path[k]),np.array(path[k+1]);u=b-a;L=np.linalg.norm(u)
            if L<1e-3:
                k+=1
                if k>=len(path)-1:self.stop();return
                continue
            u/=L;r=self.centre()-a;s=float(r@u);lat=float(u[0]*r[1]-u[1]*r[0]);left=L-s
            if k<len(path)-2 and left<.25:k+=1;continue
            if k==len(path)-2 and left<tol:self.stop();return
            head=math.atan2(u[1],u[0])+(math.pi if reverse else 0.);e=wrap(head-math.copysign(min(.9,abs(1.8*lat)),lat)*sg-self.p[2])
            if abs(e)>.6 and abs(self.pitch)<.05:
                self.send(0.,math.copysign(min(1.3,2.2*abs(e)),e));continue
            rest=left+sum(math.dist(path[i],path[i+1]) for i in range(k+1,len(path)-1));sp=min(v,max(.06,math.sqrt(2*.45*max(0.,rest))))*max(.25,1-abs(e))
            if guard and self.blocked(sg,guard):self.send(0.,0.);continue
            self.send(sg*sp,max(-1.2,min(1.2,2.2*e)))
        raise Failed(f'follow timeout at {self.p.round(2)} toward {points[-1]}')
    # --- gripper -------------------------------------------------------------
    def joints(self,**target):
        """Command several joints together and wait for measured positions."""
        end=self.now()+8;tol={'lift':.012,'slide':.012,'fingers':.012,'pads':.06,'upper':.012}
        if 'fingers' in target:target.setdefault('upper',target['fingers'])
        while self.now()<end:
            self.spin();self.send(0.,0.);ok=True
            for k,v in target.items():
                self.act[k].publish(Float64MultiArray(data=[float(v)]*len(self.names[k])))
                ok&=all(abs(self.joint.get(n,9)-v)<tol[k] for n in self.names[k])
            if ok:return
        raise Failed(f'joint target not reached: {target}')
    def hold(self,seconds,**target):
        end=self.now()+seconds
        if 'fingers' in target:target.setdefault('upper',target['fingers'])
        while self.now()<end:
            self.spin();self.send(0.,0.)
            for k,v in target.items():self.act[k].publish(Float64MultiArray(data=[float(v)]*len(self.names[k])))
    def open_for(self,size):return .1225-size/2-(.028 if size==F.E else .035)
    def locate(self,xy,size,window=.22,axis=None):
        """Block centre in the base frame from lidar, near an expected world position.
        axis: heading the face is square to (default: the robot's own), so a skewed robot measures without bias."""
        if self.scan is None:return None
        axis=self.p[2] if axis is None else axis;c,s=math.cos(axis),math.sin(axis);dx,dy=xy[0]-self.p[0],xy[1]-self.p[1];ex,ey=c*dx+s*dy,-s*dx+c*dy
        k=self.p[2]-axis;ck,sk=math.cos(k),math.sin(k);q=self.scan@np.array([[ck,sk],[-sk,ck]]);q=q[(abs(q[:,1]-ey)<size+.3)&(abs(q[:,0]-(ex-size/2))<window)&(q[:,0]>.2)]
        if len(q)<4:return None
        q=q[np.argsort(np.arctan2(q[:,1],q[:,0]))];best=None
        for g in np.split(q,np.flatnonzero((np.hypot(*np.diff(q,axis=0).T)>.05))+1):
            if len(g)<4:continue
            fit=None                                         # a pushed block may stand skewed: try face angles
            for t in np.radians(np.arange(-24,25,2)):
                u=np.array([math.cos(t),math.sin(t)]);x=g@u;y=g@np.array([-u[1],u[0]])
                near=np.sort(x)[len(x)//10];on=abs(x-near)<.014;w=np.ptp(y[on]);cost=int(on.sum())-1000*np.std(x[on])-abs(t)*2
                if size*.72<w<size*1.15 and (fit is None or cost>fit[0]):fit=(cost,u*(np.median(x[on])+size/2)+np.array([-u[1],u[0]])*(y[on].max()+y[on].min())/2)
            if fit is None or abs(fit[1][1]-ey)>.15:continue
            if best is None or abs(fit[1][1]-ey)<abs(best[1]-ey):best=(float(fit[1][0]),float(fit[1][1]))
        return None if best is None else (ck*best[0]+sk*best[1],-sk*best[0]+ck*best[1])
    def dock(self,xy,slide,yaw):
        """Same straight run-in, but onto a fixed place instead of a block the lidar sees."""
        return self.approach_once(xy,None,slide,yaw)
    def fetch_reach(self,xy,size,reach,yaw,ready=lambda:None):
        """Line up with the arm still retracted, so nothing can touch the block, then slide the jaws straight around it.
        ready() runs once the base stands still and is centred, just before the arm extends."""
        for _ in range(3):
            xy=self.approach(xy,size,reach,yaw,standoff=True);t=self.locate(xy,size,axis=yaw)
            if t is None:continue
            self.turn(self.p[2]+math.atan2(t[1],t[0]),wmax=.5,tol=.008);self.hold(.2);t=self.locate(xy,size,axis=yaw)
            if t and abs(t[1])<.02 and abs(t[0]-PAD_X-reach)<.04:
                ready();self.joints(slide=t[0]-PAD_X);return xy
            self.say('jaws not centred, lining up again',seen=t and [round(v,3) for v in t]);self.follow([tuple(self.p[:2]-.35*np.array([math.cos(yaw),math.sin(yaw)]))],v=.25,reverse=True);self.turn(yaw)
        raise Failed('could not centre the jaws on the block')
    def approach(self,xy,size,slide,yaw,standoff=False):
        for last in(False,True):
            try:return self.approach_once(xy,size,slide,yaw,standoff=standoff)
            except Failed as e:
                if last:raise
                self.say('approach retry: '+str(e));c=self.centre()-ICR*np.array([math.cos(self.p[2]),math.sin(self.p[2])]);self.follow([tuple(c-.35*np.array([math.cos(self.p[2]),math.sin(self.p[2])]))],v=.2,reverse=True);self.turn(yaw)
    def approach_once(self,xy,size,slide,yaw,v=.3,timeout=16,standoff=False):
        """Drive straight onto a block along heading yaw with the open gripper low, steering on lidar only."""
        want=PAD_X+slide;end=self.now()+timeout;seen=None;back=inside=False;e=lat=9.;xy=np.array(xy,float);start=xy.copy();c,s=math.cos(yaw),math.sin(yaw);side=np.array([-s,c]);fwd=np.array([c,s])
        while self.now()<end:
            self.spin();t=self.locate(xy,size,axis=yaw) if size else None
            if not size:seen=self.now()
            if t is not None:
                seen=self.now();cc,ss=math.cos(self.p[2]),math.sin(self.p[2]);new=np.array([self.p[0]+cc*t[0]-ss*t[1],self.p[1]+ss*t[0]+cc*t[1]]);xy=np.clip(xy+.3*(new-xy),start-.12,start+.12)
            e=float((xy-self.p[:2])@fwd)-want;lat=float((self.centre()-xy)@side);err=wrap(yaw-math.copysign(min(.5,abs(3.5*lat)),lat)-self.p[2])
            if e<.008 and not(standoff and abs(lat)>.06):self.stop();return xy
            # Do not enter the block's sides until straight and centred: otherwise back out and line up again.
            z=abs(wrap(yaw-self.p[2]));ready=abs(lat)<.018 and z<.06
            if e<.23:inside|=ready
            if inside:ready=abs(lat)<.035 and z<.12          # between the jaws already: only leave if really off
            # Lost sight: only the last few centimetres may be driven on the last fix.
            if seen is None or self.now()-seen>1. and not(e<.2 and ready):self.send(0.,0.);continue
            if standoff:back|=e<.03 and abs(lat)>.06          # arm retracted: a small offset is aimed out afterwards
            elif e<.27 and not ready:back=True
            if back:
                inside=False
                if e>.5:back=False
                else:
                    # Backwards, a nose turned toward the offset side moves the base to the other side.
                    self.send(-.25,max(-.6,min(.6,2.2*wrap(yaw+math.copysign(min(.35,3*abs(lat)),lat)-self.p[2]))));continue
            self.send(min(v,max(.06,1.3*e)),max(-.6,min(.6,2.2*err)))
        np.savez(str(self.log.name)+f'.approach_{int(self.now()-self.t0)}.npz',scan=self.scan,pose=self.p,xy=xy,size=size or 0,yaw=yaw,seen=-1 if seen is None else self.now()-seen)
        raise Failed(f'no lidar approach to {xy.round(2)}, lateral {lat:.3f}, left {e:.3f}')
    def grab(self,size,squeeze=.012):
        q=.1225-size/2+squeeze;self.hold(.9,fingers=q,upper=q if size==F.E else self.open_for(size));return [self.joint[n] for n in self.names['fingers']]
    def finish(self):
        self.stop();self.log.close();self.n.destroy_node()
