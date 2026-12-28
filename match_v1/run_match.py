#!/usr/bin/env python3
"""One 3-minute match: official layout, TR and BR as separate programs, independent referee."""
import argparse,json,os,signal,subprocess,sys,time
from datetime import datetime
from pathlib import Path
ROOT=Path(__file__).resolve().parent

def stop_process(proc):
    if proc is None:return
    for sig,seconds in ((signal.SIGINT,12),(signal.SIGTERM,4),(signal.SIGKILL,2)):
        try:os.killpg(proc.pid,sig)
        except ProcessLookupError:break
        try:proc.wait(timeout=seconds)
        except subprocess.TimeoutExpired:continue
        # Stop any leftover children in this demo's own process group only.
        try:os.killpg(proc.pid,0)
        except ProcessLookupError:break

def main():
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('--headless',action='store_true');a.add_argument('--domain',type=int,default=93);a.add_argument('--seconds',type=float,default=180.,help='shorter only for debugging');a=a.parse_args()
    out=ROOT/'output'/datetime.now().strftime(f'%Y%m%d_%H%M%S_match_{os.getpid()}');out.mkdir(parents=True);os.environ.update(ROS_DOMAIN_ID=str(a.domain),GZ_PARTITION=f'robocon-match-{os.getpid()}',ROS_LOG_DIR=str(out/'ros_logs'))
    jobs={}
    def start(name,cmd):
        with (out/f'{name}.log').open('w') as f:jobs[name]=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True,cwd=ROOT)
    def term(*_):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,term);print('Match logs:',out,flush=True);code=1
    try:
        start('gazebo',['ros2','launch',str(ROOT/'match.launch.py'),'headless:='+str(a.headless).lower()])
        import rclpy
        from rclpy.qos import qos_profile_sensor_data as Q
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Empty,Float64MultiArray
        rclpy.init();n=rclpy.create_node('match_operator');J={};clk=[0.]
        subs=[n.create_subscription(JointState,f'/{r}/joint_states',lambda m,r=r:J.__setitem__(r,{k.split('/')[-1]:v for k,v in zip(m.name,m.position)}),Q) for r in('robot1','robot2')]+[n.create_subscription(Clock,'/clock',lambda m:clk.__setitem__(0,m.clock.sec+m.clock.nanosec*1e-9),Q)]
        P=[(n.create_publisher(Float64MultiArray,f'/{r}/{c}/commands',5),v) for r in('robot1','robot2') for c,v in(('lift_position_controller',[.12]),('gripper_slide_controller',[0.]),('gripper_position_controller',[0.,0.]),('upper_controller',[0.,0.]),('pad_controller',[0.,0.]))]
        end=time.monotonic()+150
        while True:
            rclpy.spin_once(n,timeout_sec=.05)
            for p,v in P:p.publish(Float64MultiArray(data=v))
            if len(J)==2 and all(p.get_subscription_count() for p,_ in P) and all(abs(j.get('lift_joint',9)-.12)<.015 and abs(j.get('gripper_slide_joint',9))<.01 for j in J.values()):break
            if time.monotonic()>end:raise TimeoutError('robots not ready; see gazebo.log')
            if jobs['gazebo'].poll() is not None:raise RuntimeError('gazebo exited')
        start('referee',[sys.executable,'referee.py',str(out)]);start('tr',[sys.executable,'tr.py',str(out/'tr.jsonl')]);start('br',[sys.executable,'br.py',str(out/'br.jsonl')])
        go=n.create_publisher(Empty,'/match/start',10);end=time.monotonic()+60
        while go.get_subscription_count()<3 or clk[0]<=0:
            rclpy.spin_once(n,timeout_sec=.05)
            if time.monotonic()>end:raise TimeoutError('programs not ready')
        t=time.monotonic()+2
        while time.monotonic()<t:rclpy.spin_once(n,timeout_sec=.05)
        go.publish(Empty());t0=clk[0];w0=time.monotonic();print('START',flush=True)
        while clk[0]-t0<a.seconds+1.5:
            rclpy.spin_once(n,timeout_sec=.05)
            for k,p in jobs.items():
                if p.poll() is not None:raise RuntimeError(f'{k} exited; see {k}.log')
            if a.seconds<180 and 'FAILED' in (out/'tr.log').read_text()+(out/'br.log').read_text():break
        print(f'END, real-time factor {(clk[0]-t0)/(time.monotonic()-w0):.2f}',flush=True);code=0
    except KeyboardInterrupt:print('Interrupted')
    except Exception as e:print('ERROR',e)
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN);signal.signal(signal.SIGTERM,signal.SIG_IGN)
        for k in ('tr','br','referee','gazebo'):
            if k in jobs:stop_process(jobs[k])
    for k in('tr','br'):
        if (out/f'{k}.log').exists():print((out/f'{k}.log').read_text()[-2500:])
    if (out/'score.json').exists():
        s=json.loads((out/'score.json').read_text());print(json.dumps({k:v for k,v in s.items() if k!='blocks_final'},indent=1))
    return code

if __name__=='__main__':raise SystemExit(main())
