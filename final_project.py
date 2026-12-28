#!/usr/bin/env python3
"""Isolated Gazebo TR training mission. Actual observations/feedback determine PASS.
Does not run on hardware or claim full Robocon competition/scoring compliance.
"""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import random
import signal
import socket
import subprocess
import sys
import time
import yaml

from competition_demo import stop_process
from goal_selection import yaw_of
from match_control import stationary
from park_lift import joint_position,lift_position,slide_position,SLIDE_PICK_MAX,SLIDE_EXTENDED
from reference_map import write_map

ROOT=Path(__file__).resolve().parent
NS='/robot1'
NAV_NODES=('controller_server','planner_server','smoother_server','behavior_server','velocity_smoother','collision_monitor','bt_navigator')


def angle_error(a,b):return math.atan2(math.sin(a-b),math.cos(a-b))
def world_point(p,xy):
    x,y,yaw=p;return (x+math.cos(yaw)*xy[0]-math.sin(yaw)*xy[1],y+math.sin(yaw)*xy[0]+math.cos(yaw)*xy[1])
def standoff_pose(target,current,dist):
    yaw=math.atan2(target[1]-current[1],target[0]-current[0])
    return target[0]-dist*math.cos(yaw),target[1]-dist*math.sin(yaw),yaw

def in_bounds(p,b):return b[0]<=p[0]<=b[1] and b[2]<=p[1]<=b[3]

# Finger centre is slide+0.235 m from base. Grasp 50 mm behind the block centre: with less,
# the cross bar lands on the block's front edge while lowering and spoils the grip.
SLIDE_TO_GRASP=.285
LIFT_CLEAR=.22   # fingers pass above a 200 mm block
LIFT_GRASP=-.09  # grip low: the block then stays visible above the carriage
LIFT_CARRY=.16   # carried block bottom (~0.22 m) stays above the lidar plane

def pickup_slide(target_x):
    q=target_x-SLIDE_TO_GRASP
    if not .59<=q<=SLIDE_PICK_MAX:raise ValueError('Target is outside the stationary gripper reach')
    return q


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',choices=['vision','navigation','mission'],default='mission');parser.add_argument('--rviz',action='store_true');parser.add_argument('--startup-timeout',type=float,default=150)
    parser.add_argument('--headless',action='store_true',help='No Gazebo window; sensors are still rendered');parser.add_argument('--domain',type=int,help='ROS_DOMAIN_ID (default: random 40-80)')
    args=parser.parse_args()
    if args.startup_timeout<=0:parser.error('startup-timeout must be positive')
    try:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:s.bind(('127.0.0.1',0))
    except OSError as e:
        print(f'ROS 2 DDS unavailable: {e}. Run this in the ordinary Ubuntu terminal.',file=sys.stderr);return 2
    if not args.headless and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):print('Gazebo requires the desktop session.',file=sys.stderr);return 2
    out=ROOT/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S')+f'_final_{os.getpid()}');out.mkdir(parents=True)
    os.environ['ROS_DOMAIN_ID']=str(args.domain if args.domain is not None else random.randint(40,80));os.environ['GZ_PARTITION']=f'robocon-final-{os.getpid()}';os.environ['ROS_LOG_DIR']=str(out/'ros_logs')
    cfg=yaml.safe_load((ROOT/'config/mission_training.yaml').read_text());layout=yaml.safe_load((ROOT/'config/sim_layout.yaml').read_text());spawn=layout['competition']['robot1_spawn'];bounds=cfg['nav_bounds']
    report={'stage_requested':args.stage,'status':'RUNNING','steps':{},'errors':[],'scenario':'training ground drop, not official Transfer Area','ros_domain_id':os.environ['ROS_DOMAIN_ID']}
    jobs={};node=None;initialized=False;nav=None;active_goal=None;started=False;zero=None
    def save(): (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    def mark(name,data=True):report['steps'][name]=data;save();print(f'[{name}] {data}',flush=True)
    def start(name,command):
        with (out/f'{name}.log').open('w') as f:jobs[name]=subprocess.Popen(command,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        print(f'Started {name}: {out/name}.log',flush=True)
    def check_jobs():
        for name,p in jobs.items():
            if p.poll() is not None:raise RuntimeError(f'{name} exited {p.returncode}; inspect {name}.log')
    def helper(action,timeout=40):
        with (out/f'match_{action}.log').open('w') as f:
            p=subprocess.Popen([sys.executable,str(ROOT/'match_control.py'),action,'--timeout',str(timeout)],stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                end=time.monotonic()+timeout+24
                while p.poll() is None:
                    check_jobs()
                    if time.monotonic()>end:raise TimeoutError(f'Match {action} timed out')
                    time.sleep(.15)
                if p.returncode:raise RuntimeError(f'Match {action} failed: see match_{action}.log')
            finally:
                if p.poll() is None:stop_process(p)
    def terminate(*_):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,terminate)
    print(f'Final project logs: {out}',flush=True);save()
    try:
        mesh=Path(os.environ.get('ROBOCON_WS',str(Path.home()/'robocon2027_competition_ws')))/'src/robocon2027_competition_simulator/models/robocon2027_field/meshes/Robocon2027.stl'
        mapfile,stats=write_map(mesh,out/'reference');mark('cad_reference_map',stats)
        start('gazebo',['ros2','launch',str(ROOT/'launch/competition_safe.launch.py'),'spawn_mode:=competition','scene:=mission','start_slam:=false','start_navigation:=false','headless:='+str(args.headless).lower()])
        helper('ready',args.startup_timeout);mark('legal_compact_setup',True)
        start('vision',[sys.executable,str(ROOT/'vision_node.py')])
        start('evidence',[sys.executable,str(ROOT/'evidence_node.py'),'--out',str(out/'evidence')])
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.time import Time
        from rclpy.duration import Duration
        from rclpy.action import ActionClient
        from action_msgs.msg import GoalStatus
        from tf2_ros import Buffer,TransformListener
        from geometry_msgs.msg import PointStamped,PoseWithCovarianceStamped,TwistStamped
        from sensor_msgs.msg import JointState,LaserScan
        from std_msgs.msg import String,Float64MultiArray
        from tf2_msgs.msg import TFMessage
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
        from lifecycle_msgs.srv import GetState,ChangeState
        from lifecycle_msgs.msg import Transition
        from nav2_msgs.action import NavigateToPose,ComputePathToPose
        from nav2_msgs.srv import ManageLifecycleNodes
        rclpy.init(args=[]);initialized=True
        node=Node('final_training_mission',namespace='robot1',parameter_overrides=[Parameter('use_sim_time',value=True)],cli_args=['--ros-args','-r','/tf:=/robot1/tf','-r','/tf_static:=/robot1/tf_static'])
        buf=Buffer(node=node);listener=TransformListener(buf,node,spin_thread=False);data={};rx={};counts={}
        def receive(key,m):data[key]=m;rx[key]=time.monotonic();counts[key]=counts.get(key,0)+1
        subs=[]
        for key,typ,topic,qos in [('joint',JointState,NS+'/joint_states',qos_profile_sensor_data),('scan',LaserScan,NS+'/scan',qos_profile_sensor_data),('target',PointStamped,NS+'/vision/target',10),('vision',String,NS+'/vision/detections',10),('score',String,'/competition/scoreboard',10),('amcl',PoseWithCovarianceStamped,NS+'/amcl_pose',10)]:subs.append(node.create_subscription(typ,topic,lambda m,k=key:receive(k,m),qos))
        # Mirror only physical odom/base/joint transforms, not AMCL map->odom.
        # The evaluation SLAM publishes to a separate TF topic and cannot change Nav2 pose.
        mirror=node.create_publisher(TFMessage,NS+'/slam_eval_tf',100)
        def mirror_tf(m):
            transforms=[t for t in m.transforms if t.child_frame_id!='robot1/odom']
            if transforms:mirror.publish(TFMessage(transforms=transforms))
        subs.append(node.create_subscription(TFMessage,NS+'/tf',mirror_tf,qos_profile_sensor_data))
        subs.append(node.create_subscription(OccupancyGrid,NS+'/slam_eval_grid',lambda m:receive('slam_eval_map',m),QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        vel=node.create_publisher(TwistStamped,NS+'/cmd_vel_nav',10)
        init=node.create_publisher(PoseWithCovarianceStamped,NS+'/initialpose',10)
        joints={k:node.create_publisher(Float64MultiArray,NS+'/'+c+'/commands',10) for k,c in [('lift','lift_position_controller'),('slide','gripper_slide_controller'),('fingers','gripper_position_controller')]}
        def now():return node.get_clock().now().nanoseconds*1e-9  # motion limits use simulation time
        def spin():check_jobs();rclpy.spin_once(node,timeout_sec=.05)
        def fresh(key,age=.65):return time.monotonic()-rx.get(key,0.)<age
        def wait(pred,seconds,label):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                spin()
                if pred():return
            raise TimeoutError(label)
        def settle(seconds):
            # A server can be visible before its reply path is; calling at once can lose the reply.
            end=time.monotonic()+seconds
            while time.monotonic()<end:spin()
        def service(typ,name,req,timeout=45):
            c=node.create_client(typ,name)
            try:
                wait(c.service_is_ready,30,name+' discovery');settle(.5);f=c.call_async(req);wait(f.done,timeout,name+' response');return f.result()
            finally:node.destroy_client(c)
        def active(name):return service(GetState,NS+'/'+name+'/get_state',GetState.Request(),10).current_state.label=='active'
        def startup(manager,nodes):
            req=ManageLifecycleNodes.Request();req.command=ManageLifecycleNodes.Request.STARTUP
            for n in nodes:active(n)  # every node answers, so discovery is complete
            settle(2.)
            try:
                if not service(ManageLifecycleNodes,NS+f'/lifecycle_manager_{manager}/manage_nodes',req,60).success:raise RuntimeError(f'{manager} lifecycle failed')
            except TimeoutError:
                # The reply can be lost under load; the nodes' own states are the evidence that matters.
                inactive=[n for n in nodes if not active(n)]
                if inactive:raise RuntimeError(f'{manager} nodes not active: {inactive}')
        def pose(parent='robot1/map'):
            try:
                t=buf.lookup_transform(parent,'robot1/base_footprint',Time()).transform
                return (t.translation.x,t.translation.y,yaw_of(t.rotation))
            except Exception:return None
        def target():
            if not fresh('target',.5):return None
            m=data['target'];return (m.point.x,m.point.y,m.point.z) if m.header.frame_id=='robot1/base_footprint' else None
        def command(v=0.,w=0.):
            m=TwistStamped();m.header.stamp=node.get_clock().now().to_msg();m.header.frame_id='robot1/base_footprint';m.twist.linear.x=v;m.twist.angular.z=w;vel.publish(m)
        def zero():
            for _ in range(5):command();spin();time.sleep(.03)
        def match_ok():
            if not fresh('score',1.5) or not json.loads(data['score'].data).get('running'):raise RuntimeError('Simulated match not running')
            if not fresh('joint') or not fresh('scan',1.):raise RuntimeError('Lost joint/scan feedback')
        pose_log={'t':0.,'f':(out/'pose_estimates.csv').open('w')};pose_log['f'].write('sim_time,amcl_x,amcl_y,amcl_yaw,odom_x,odom_y,odom_yaw\n')
        def region_guard(egress=False):
            match_ok();p=pose();od=pose('robot1/odom')
            if p is None or od is None:raise RuntimeError('Localization TF unavailable')
            predicted=world_point(spawn,od[:2])
            if time.monotonic()-pose_log['t']>.2:
                pose_log['t']=time.monotonic();sim=node.get_clock().now().nanoseconds*1e-9
                pose_log['f'].write(','.join(f'{v:.4f}' for v in (sim,*p,*predicted,spawn[2]+od[2]))+'\n');pose_log['f'].flush()
            if math.dist(p[:2],predicted)>.45:raise RuntimeError(f'AMCL vs start-referenced odometry discrepancy: amcl={p}, odom={predicted}')
            if egress:
                if abs(predicted[0]-spawn[0])>.18 or not spawn[1]-.08<=predicted[1]<=-4.05:raise RuntimeError('Egress left its known straight corridor')
            elif not in_bounds(p,bounds) or not in_bounds(predicted,bounds):raise RuntimeError('Robot left red training corridor')
            return p
        def require_stationary():
            zero();wait(lambda:fresh('joint') and stationary(data['joint'],'robot1'),4,'wheels stationary')
        def move_joint(which,values,names,tolerance=.008,timeout=10):
            require_stationary();end=now()+timeout
            while now()<end:
                spin();region_guard()
                if not stationary(data['joint'],'robot1'):raise RuntimeError('Wheel motion during manipulation')
                measured=[joint_position(data['joint'],'robot1',k) for k in names]
                if all(m is not None and abs(v-m)<=tolerance for m,v in zip(measured,values)):return measured
                joints[which].publish(Float64MultiArray(data=list(values)));time.sleep(.06)
            raise TimeoutError(f'{which} target not verified: {measured}')
        def slide(q):return move_joint('slide',[q],['gripper_slide_joint'])
        def lift(q):return move_joint('lift',[q],['lift_joint'])
        def fingers(q):return move_joint('fingers',[q,q],['left_finger_joint','right_finger_joint'])
        def grasp_close():
            require_stationary();end=now()+2.0
            while now()<end:
                spin();region_guard()
                if not stationary(data['joint'],'robot1'):raise RuntimeError('Wheel motion during grasp')
                joints['fingers'].publish(Float64MultiArray(data=[.055,.055]));time.sleep(.06)
            measured=[joint_position(data['joint'],'robot1',n) for n in ('left_finger_joint','right_finger_joint')]
            if any(v is None for v in measured):raise RuntimeError('No finger feedback after close')
            return measured
        def nav_goal(goal,label):
            nonlocal active_goal
            if not in_bounds(goal,bounds):raise RuntimeError('Goal outside training corridor')
            region_guard();require_stationary();req=NavigateToPose.Goal();req.pose.header.frame_id='robot1/map';req.pose.header.stamp=node.get_clock().now().to_msg();req.pose.pose.position.x,req.pose.pose.position.y=goal[:2];req.pose.pose.orientation.z=math.sin(goal[2]/2);req.pose.pose.orientation.w=math.cos(goal[2]/2)
            # Ask the installed planner to validate the initial route before executing.
            plan=ComputePathToPose.Goal();plan.goal=req.pose;plan.planner_id='GridBased';plan.use_start=False
            pf=planner.send_goal_async(plan);wait(pf.done,10,label+' path acknowledgement');ph=pf.result()
            if not ph.accepted:raise RuntimeError(label+' path rejected')
            pr=ph.get_result_async();wait(pr.done,15,label+' path result')
            planned=pr.result()
            if planned.status!=GoalStatus.STATUS_SUCCEEDED or not planned.result.path.poses:raise RuntimeError(label+' no path')
            if any(not in_bounds((pp.pose.position.x,pp.pose.position.y),bounds) for pp in planned.result.path.poses):raise RuntimeError(label+' initial path outside red training corridor')
            f=nav.send_goal_async(req);wait(f.done,10,label+' acknowledgement');active_goal=f.result()
            if not active_goal.accepted:raise RuntimeError(label+' rejected')
            res=active_goal.get_result_async();end=now()+60
            while not res.done():
                spin();region_guard()
                if (lift_position(data['joint'],'robot1') is None or slide_position(data['joint'],'robot1') is None or lift_position(data['joint'],'robot1')<.09 or slide_position(data['joint'],'robot1')>.24):raise RuntimeError('Manipulation envelope not in travel pose')
                if now()>end:raise TimeoutError(label+' navigation timed out')
            status=res.result().status;active_goal=None;require_stationary();p=pose()
            if status!=GoalStatus.STATUS_SUCCEEDED or math.dist(p[:2],goal[:2])>.25:raise RuntimeError(f'{label}: Nav2 status {status}, pose {p}')
            mark(label,{'goal':list(goal),'map_pose':list(p),'error_m':math.dist(p[:2],goal[:2])})
        def turn_to(yaw,timeout=20):
            end=now()+timeout
            while now()<end:
                spin();error=angle_error(yaw,region_guard()[2])
                if abs(error)<.05:require_stationary();return
                command(0.,math.copysign(min(.45,max(.12,1.2*abs(error))),error))
            raise TimeoutError('Survey turn did not finish')
        def align(locate,label,timeout=30):
            """Turn, then creep until the located base-frame point is at the grasp distance."""
            end=now()+timeout;stable=0
            while now()<end:
                spin();region_guard();t=locate()
                if t is None:command();stable=0;continue
                ex=t[0]-.95
                if abs(ex)<.012 and abs(t[1])<.025:
                    command();stable+=1
                    if stable>=8:return
                    continue
                stable=0;heading=math.atan2(t[1],t[0]);w=max(-.18,min(.18,1.4*heading));v=0.
                # Minimum creep speed: a pure P term stalls just short of the tolerance.
                if abs(heading)<.12 and abs(ex)>=.01:v=math.copysign(min(.055,max(.02,.5*abs(ex))),ex)
                command(v,w)
            raise TimeoutError(label+' alignment did not converge (obstacle guard remains active)')
        wait(lambda:fresh('vision',1.5),args.startup_timeout,'No synchronized RGB-D detection heartbeat; inspect vision.log and camera bridge')
        mark('rgbd_stream',json.loads(data['vision'].data))
        if args.stage=='vision':report['status']='PASS';save();return 0
        helper('start',20);started=True;mark('match_start',True)
        start('navigation',['ros2','launch',str(ROOT/'launch/nav_robot1.launch.py'),f'map:={mapfile}','navigation_autostart:=false','localization_autostart:=false'])
        startup('localization',('map_server','amcl'))
        wait(lambda:init.get_subscription_count()>0,args.startup_timeout,'AMCL initialpose subscriber')
        deadline=time.monotonic()+args.startup_timeout
        for name in ('map_server','amcl'):
            while not active(name):
                if time.monotonic()>deadline:raise TimeoutError(name+' activation')
                spin()
        wait(lambda:pose('robot1/odom') is not None,20,'drive odometry after start')
        end=time.monotonic()+1.0
        while time.monotonic()<end:spin()
        estimate=PoseWithCovarianceStamped();estimate.header.frame_id='robot1/map';estimate.pose.pose.position.x,estimate.pose.pose.position.y=spawn[:2];estimate.pose.pose.orientation.z=math.sin(spawn[2]/2);estimate.pose.pose.orientation.w=math.cos(spawn[2]/2);estimate.pose.covariance[0]=.02;estimate.pose.covariance[7]=.02;estimate.pose.covariance[35]=.02
        old=counts.get('amcl',0)
        for _ in range(3):
            estimate.header.stamp=(node.get_clock().now()-Duration(seconds=.2)).to_msg();init.publish(estimate)
            end=time.monotonic()+.6
            while time.monotonic()<end:spin()
            if counts.get('amcl',0)>old and pose() is not None:break
        wait(lambda:counts.get('amcl',0)>old and pose() is not None,20,'AMCL localization with CAD reference map')
        mark('localization',{'map_pose':list(pose()),'source':'AMCL using known setup prior; no Gazebo ground truth'})
        startup('navigation',NAV_NODES)
        nav=ActionClient(node,NavigateToPose,NS+'/navigate_to_pose');wait(nav.server_is_ready,20,'navigation action server')
        planner=ActionClient(node,ComputePathToPose,NS+'/compute_path_to_pose');wait(planner.server_is_ready,20,'planner action server')
        start('slam_eval',['ros2','launch',str(ROOT/'launch/slam_eval.launch.py')])
        # Under load the launch file can miss a lifecycle event and leave SLAM inactive.
        deadline=time.monotonic()+args.startup_timeout
        while 'slam_eval_map' not in data and time.monotonic()<deadline:
            end=time.monotonic()+12
            while 'slam_eval_map' not in data and time.monotonic()<end:spin()
            if 'slam_eval_map' in data:break
            try:
                state=service(GetState,NS+'/slam_eval/get_state',GetState.Request(),10).current_state.label
                step={'unconfigured':Transition.TRANSITION_CONFIGURE,'inactive':Transition.TRANSITION_ACTIVATE}.get(state)
                if step:
                    print(f'Passive SLAM is {state}; requesting next lifecycle step',flush=True);req=ChangeState.Request();req.transition.id=step;service(ChangeState,NS+'/slam_eval/change_state',req,20)
            except TimeoutError:pass
        wait(lambda:'slam_eval_map' in data,1,'Passive SLAM did not publish measured occupancy grid; see slam_eval.log')
        mark('passive_slam_started',{'map_frame':data['slam_eval_map'].header.frame_id,'navigation_source':'AMCL CAD reference; isolated measured SLAM for evaluation'})
        def save_slam_evaluation():
            m=data['slam_eval_map'];known=sum(v>=0 for v in m.data);info={'known_area_m2':known*m.info.resolution**2,'free_cells':sum(0<=v<=20 for v in m.data),'frame':m.header.frame_id}
            dest=out/'measured_slam_map'
            with (out/'save_measured_slam.log').open('w') as f:
                cp=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-t',NS+'/slam_eval_grid','-f',str(dest),'--fmt','pgm','--ros-args','-p','map_subscribe_transient_local:=true','-p','save_map_timeout:=15.0'],stdout=f,stderr=subprocess.STDOUT,timeout=30)
            if cp.returncode or not dest.with_suffix('.pgm').is_file():raise RuntimeError('Measured SLAM map save failed')
            info['file']=str(dest.with_suffix('.yaml'));mark('measured_slam_map',info)
        if args.rviz:start('rviz',['ros2','launch','robocon2027_competition_simulator','rviz_robot1.launch.py','rviz_config:='+str(ROOT/'sim/robot1_final.rviz')])
        # Leave the small legal start box straight, while compact and through the existing Collision Monitor.
        od0=pose('robot1/odom');end=now()+20
        while now()<end:
            spin();region_guard(egress=True);od=pose('robot1/odom');d=math.dist(od[:2],od0[:2]);
            if d>=cfg['egress_distance_m']:break
            command(.12, max(-.18,min(.18,1.5*angle_error(od0[2],od[2]))))
        else:raise TimeoutError('Egress failed to progress')
        require_stationary();mark('start_zone_egress',{'wheel_odom_displacement_m':d,'map_pose':list(pose())})
        slide(SLIDE_EXTENDED);turn_to(cfg['survey_yaw']);mark('survey_turn',{'map_pose':list(pose())})
        wait(lambda:target() is not None and .035<target()[2]<.23,12,'Red ground block not observed from survey pose')
        t=target();p=pose();map_target=world_point(p,t[:2]);goal=standoff_pose(map_target,p,cfg['pickup_standoff_m']);mark('vision_target',{'base_m':list(t),'map_xy_m':list(map_target),'uses_image_depth_not_spawn_coordinates':True})
        # Nav2 hunts around goals this close and can swing the block into the stop polygon,
        # so it is used only for real travel; align() covers short distances.
        if math.dist(goal[:2],p[:2])>.60:nav_goal(goal,'approach_navigation')
        # Fine approach: never bypass Collision Monitor; red block stays beyond the stop polygon.
        align(lambda:t if (t:=target()) is not None and .035<t[2]<.23 else None,'Visual')
        require_stationary();t=target()
        if t is None or abs(t[0]-.95)>=.015 or abs(t[1])>=.035:raise RuntimeError('Target lost or moved outside reach after stopping')
        mark('vision_alignment',{'target_base_m':list(t)})
        if args.stage=='navigation':save_slam_evaluation();report['status']='PASS';save();return 0
        def sweep_clear(expected=None):
            # The stationary long reach extends outside the normal travel stop polygon.
            # All live non-target scan returns in its swept corridor block extension.
            match_ok();scan=data['scan'];hits=[]
            for i,r in enumerate(scan.ranges):
                if not math.isfinite(r) or not scan.range_min<=r<=scan.range_max:continue
                a=scan.angle_min+i*scan.angle_increment;x,y=r*math.cos(a),r*math.sin(a)
                if .35<=x<=1.18 and abs(y)<=.29:
                    if expected is None or math.dist((x,y),expected)>.16:hits.append((x,y))
            if hits:raise RuntimeError(f'Stationary reach corridor obstructed by {len(hits)} non-target lidar returns')
        sweep_clear(t[:2]);q=pickup_slide(t[0]);fingers(-.0825);lift(LIFT_CLEAR);slide(q);lift(LIFT_GRASP);mark('gripper_closed',grasp_close());lift(LIFT_CARRY);slide(SLIDE_EXTENDED)
        wait(lambda:target() is not None and .29<target()[0]<.66 and target()[2]>.22,8,'No RGB-D evidence that block is lifted and retracted with gripper')
        mark('pickup_verified',{'target_base_m':list(target()),'verification':'RGB-D observed raised block in travel envelope; no fake attach'})
        nav_goal(cfg['drop_base_pose'],'transport_navigation')
        wait(lambda:target() is not None and .29<target()[0]<.66 and target()[2]>.22,5,'Block not observed after transport')
        mark('transport_verified',{'target_base_m':list(target())})
        def pad_in_base():
            p=pose()
            if p is None:return None
            dx,dy=cfg['drop_pad'][0]-p[0],cfg['drop_pad'][1]-p[1];c,q=math.cos(p[2]),math.sin(p[2]);return c*dx+q*dy,-q*dx+c*dy
        align(pad_in_base,'Drop pad');require_stationary()
        sweep_clear();slide(pickup_slide(.95));lift(LIFT_GRASP);fingers(-.0825);lift(LIFT_CLEAR);slide(SLIDE_EXTENDED)
        wait(lambda:target() is not None and .035<target()[2]<.23 and math.dist(world_point(pose(),target()[:2]),cfg['drop_pad'][:2])<.22,10,'No visual evidence of block on training drop pad')
        mark('delivery_verified',{'observed_map_xy_m':list(world_point(pose(),target()[:2])),'pad_xy_m':cfg['drop_pad'][:2],'official_scoring':False})
        save_slam_evaluation();report['status']='PASS';save();print('Training mission complete; see report.json.',flush=True);return 0
    except KeyboardInterrupt:report['errors'].append('Interrupted by user');return 130
    except Exception as e:report['errors'].append(str(e));print(f'ERROR: {e}',file=sys.stderr);return 1
    finally:
        # A second Ctrl+C must not abort cleanup and orphan Gazebo/Nav2.
        signal.signal(signal.SIGINT,signal.SIG_IGN);signal.signal(signal.SIGTERM,signal.SIG_IGN)
        if active_goal is not None and node is not None:
            try:
                f=active_goal.cancel_goal_async();end=time.monotonic()+3
                while not f.done() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
            except Exception:pass
        if zero:
            try:zero()
            except Exception:pass
        if started and jobs.get('gazebo') and jobs['gazebo'].poll() is None:
            try:helper('stop',20)
            except Exception as e:report['errors'].append(f'match stop: {e}')
        if nav is not None:nav.destroy()
        if node is not None:node.destroy_node()
        if initialized and rclpy.ok():rclpy.shutdown()
        for p in reversed(list(jobs.values())):stop_process(p)
        cleanup_failed=report['status']=='PASS' and bool(report['errors'])
        if report['status']=='RUNNING' or cleanup_failed:report['status']='FAIL'
        save();print(f'Final report: {out}/report.json',flush=True)
        if cleanup_failed:return 1

if __name__=='__main__':raise SystemExit(main())
