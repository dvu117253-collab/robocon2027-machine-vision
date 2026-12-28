#!/usr/bin/env python3
"""Independent referee: scores Rulebook section 8 from Gazebo poses and records annotated video.

It sends nothing to the robots. Transfer: 5 per block, once. Towers are scored on the final state.
"""
import json,math,signal,sys,threading
from pathlib import Path
import cv2
import numpy as np
import field as F
SEQ=[('earth',10),('earth',20),('sky',40)];DURATION=180.

def rot(q):
    x,y,z,w=q;return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

class Referee:
    def __init__(self):self.transfer={};self.events=[];self.prev={};self.still={};self.violations={}
    @staticmethod
    def extent(R,h):return np.abs(R).sum(1)*h
    def update(self,t,B,held):
        """B: name -> (xyz, rotation). held: names currently touched by a gripper."""
        for n,(p,R) in B.items():
            h=(F.E if n.startswith('earth') else F.S)/2;e=self.extent(R,h);o=self.prev.get(n);self.prev[n]=p
            moving=o is None or np.linalg.norm(p-o)>.0015;self.still[n]=0 if moving else self.still.get(n,0)+1
            x0,x1,y0,y1=F.TRANSFER;inside=x0<=p[0]-e[0] and p[0]+e[0]<=x1 and y0<=p[1]-e[1] and p[1]+e[1]<=y1
            if n not in self.transfer and inside and self.still[n]>=3 and n not in held and p[2]>F.L1:
                self.transfer[n]=round(t,1);self.events.append((round(t,1),f'+5 transfer {n}'))
            floor=F.floor_z(p)
            if n not in self.violations and p[2]-e[2]<floor+.03:
                level=floor>0
                ok=inside or any(a-.0<=p[0]<=b and c<=p[1]<=d for a,b,c,d in F.SPOTS.values()) if level else (lambda A:A[0]-.02<=p[0]<=A[1]+.02 and A[2]-.02<=p[1]<=A[3]+.02)(F.STORAGE if n.startswith('earth') else F.SHARED)
                if not ok:self.violations[n]=round(t,1);self.events.append((round(t,1),f'VIOLATION {n} on the floor outside its areas'))
    def towers(self,B,held):
        out={}
        for s,(x0,x1,y0,y1) in F.SPOTS.items():
            z=F.L1;score=0;parts=[]
            for kind,pts in SEQ:
                size=F.E if kind=='earth' else F.S;hit=None
                for n,(p,R) in B.items():
                    if not n.startswith(kind) or n in held or n in self.violations or abs(p[2]-z-size/2)>.03:continue
                    e=self.extent(R,size/2);base=x0<=p[0]-e[0] and p[0]+e[0]<=x1 and y0<=p[1]-e[1] and p[1]+e[1]<=y1 if z==F.L1 else x0<=p[0]<=x1 and y0<=p[1]<=y1
                    if base:hit=(n,R);break
                if not hit:break
                if kind=='sky' and hit[1][2,0]<.97:parts.append(hit[0]+' (red not up: 0)');break  # block +x is the red half
                parts.append(hit[0]);score+=pts;z+=size
            if parts:out[s]={'blocks':parts,'points':score,'complete':len(parts)==3 and score==70}
        return out
    def result(self,B,held):
        T=self.towers(B,held);a,b=5*len(self.transfer),sum(v['points'] for v in T.values());done=[s for s,v in T.items() if v['complete']]
        return {'transfer_points':a,'tower_points':b,'total':a+b,'delivered':self.transfer,'towers':T,'sanctuary_mandate':len(done)>=2 and any('shared' in s for s in done),'violations':self.violations,'events':self.events}

def main():
    out=Path(sys.argv[1])
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image,JointState
    from std_msgs.msg import Empty
    import gz.transport13 as gz
    from gz.msgs10.pose_v_pb2 import Pose_V
    rclpy.init();n=Node('referee');R=Referee();st={'t0':None,'B':{},'t':0.,'rob':{},'final':None,'last':-1.};J={'robot1':{},'robot2':{}};lock=threading.Lock();vid={};nxt={};track=(out/'poses.csv').open('w');track.write('t,name,x,y,z,yaw,pitch\n')
    def poses(m):
        t=m.header.stamp.sec+m.header.stamp.nsec*1e-9
        with lock:
            if t-st['last']<.095:return
            st['last']=t
            for q in m.pose:
                p=np.array([q.position.x,q.position.y,q.position.z]);M=rot((q.orientation.x,q.orientation.y,q.orientation.z,q.orientation.w))
                if q.name.startswith(('earth_','sky_')):st['B'][q.name]=(p,M)
                elif q.name in J:st['rob'][q.name]=(p,M)
            st['t']=t
            if st['t0'] is None:return
            el=t-st['t0'];held=set()
            for b,(p,M) in st['B'].items():
                if R.still.get(b,9)<3:track.write(f'{el:.2f},{b},{p[0]:.4f},{p[1]:.4f},{p[2]:.4f},{math.atan2(M[1,0],M[0,0]):.4f},{math.asin(max(-1,min(1,-M[2,0]))):.4f}\n')
            for r,(p,M) in st['rob'].items():
                track.write(f'{el:.2f},{r},{p[0]:.4f},{p[1]:.4f},{p[2]:.4f},{math.atan2(M[1,0],M[0,0]):.4f},{math.asin(-M[2,0]):.4f}\n');j=J[r]
                if not j:continue
                g=p+M@np.array([.32+j['slide'],0,.15+j['lift']])
                for b,(c,_) in st['B'].items():
                    s=(F.E if b.startswith('earth') else F.S)/2;d=M.T@(c-g)
                    if np.linalg.norm(d[:2])<s and abs(d[2])<s+.03 and .1225-j['finger']<s+.008:held.add(b)
            # A block resting on a held block is carried too.
            for b,(c,_) in st['B'].items():
                if any(abs(c[0]-st['B'][h][0][0])<.12 and abs(c[1]-st['B'][h][0][1])<.12 and 0<c[2]-st['B'][h][0][2]<.4 for h in list(held)):held.add(b)
            if el<=DURATION:R.update(el,st['B'],held);st['res']=R.result(st['B'],held)
            elif st['final'] is None:
                st['final']=R.result(st['B'],held);st['final']['blocks_final']={k:[round(float(v),3) for v in p] for k,(p,_) in st['B'].items() if p[2]>.58};(out/'score.json').write_text(json.dumps(st['final'],indent=2)+'\n')
    def joint(r,m):
        j={a.split('/')[-1]:b for a,b in zip(m.name,m.position)};J[r]={'slide':j['gripper_slide_joint'],'lift':j['lift_joint'],'finger':max(j['left_finger_joint'],j['right_finger_joint'])}
    def cam(k,m):
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;im=np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,3)[...,::-1].copy()
        with lock:res=st.get('final') or st.get('res');el=None if st['t0'] is None else max(0.,min(DURATION,t-st['t0']))
        if el is None:return
        cv2.rectangle(im,(0,0),(960,34),(25,25,25),-1);cv2.putText(im,f'{int(el//60)}:{el%60:04.1f} / 3:00   RED {res["total"] if res else 0}   (transfer {res["transfer_points"] if res else 0} + towers {res["tower_points"] if res else 0})',(10,24),cv2.FONT_HERSHEY_SIMPLEX,.65,(255,255,255),1,cv2.LINE_AA)
        if k not in vid:vid[k]=cv2.VideoWriter(str(out/f'{k}.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),10,(960,540));nxt[k]=t
        while nxt[k]<=t:vid[k].write(im);nxt[k]+=.1
    def begin(_):
        with lock:st['t0']=st['t']
    q=qos_profile_sensor_data;subs=[n.create_subscription(Empty,'/match/start',begin,10)]+[n.create_subscription(JointState,f'/{r}/joint_states',lambda m,r=r:joint(r,m),q) for r in J]+[n.create_subscription(Image,f'/match/cam_{k}',lambda m,k=k:cam(k,m),q) for k in('wide','l1')]
    g=gz.Node();g.subscribe(Pose_V,'/world/robocon2027/dynamic_pose/info',poses)
    signal.signal(signal.SIGTERM,signal.getsignal(signal.SIGINT))
    try:
        while rclpy.ok():rclpy.spin_once(n,timeout_sec=.1)
    except BaseException:pass
    with lock:
        if st['final'] is None and st.get('res'):(out/'score.json').write_text(json.dumps({**st['res'],'incomplete':True},indent=2)+'\n')
        for v in vid.values():v.release()
        track.close()

if __name__=='__main__':main()
