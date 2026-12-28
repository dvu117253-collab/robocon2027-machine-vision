#!/usr/bin/env python3
"""End-to-end smoke test for the existing Robocon Gazebo robot (ordinary Ubuntu terminal).
Only starts and stops its own process groups. Never claims runtime success from old maps.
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

from goal_selection import choose_goal, yaw_of
from park_lift import lift_position, slide_position, is_travel_position, SLIDE_EXTENDED
from navigation_diagnostics import floor_odom_bounds, floor_margin, scan_stop_zone

ROOT=Path(__file__).resolve().parent
NS='/robot1'
NAV_NODES=('controller_server','planner_server','smoother_server','behavior_server',
           'velocity_smoother','collision_monitor','bt_navigator')
# A persistent stop-zone hit is a test failure, never a reason to disable the guard.
MOTION_FAULTS=('wheel_odometry_without_map_progress','lift_not_clear_of_scan',
               'stop_zone_already_blocked','stop_zone_blocked_during_goal','floor_boundary_margin')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mapping-goals',type=int,default=3)
    p.add_argument('--goal-timeout',type=float,default=100)
    p.add_argument('--startup-timeout',type=float,default=120)
    p.add_argument('--domain',type=int,default=None)
    p.add_argument('--rviz',action='store_true')
    p.add_argument('--mapping-only',action='store_true',help='Save the new map and stop before offline navigation')
    args=p.parse_args()
    if not 1<=args.mapping_goals<=12 or args.goal_timeout<=0 or args.startup_timeout<=0:
        p.error('mapping-goals must be 1..12 and timeouts positive')
    if args.domain is not None and not 0<=args.domain<=101:
        p.error('domain must be 0..101')
    # Isolate this launch from other ROS and Gazebo work. No system settings changed.
    os.environ['ROS_DOMAIN_ID']=str(args.domain if args.domain is not None else random.randint(40,80))
    os.environ['GZ_PARTITION']=f'robocon-autotest-{os.getpid()}'
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S')+f'_{os.getpid()}'
    out=ROOT/'runs'/stamp
    out.mkdir(parents=True,exist_ok=False)
    os.environ['ROS_LOG_DIR']=str(out/'ros_logs')
    report={'run':stamp,'ros_domain_id':os.environ['ROS_DOMAIN_ID'],'simulation':'NOT_RUN',
            'mapping':'NOT_RUN','navigation':'NOT_RUN','exploration_goals':[], 'errors':[]}
    jobs={}; node=None; nav=None; initialized=False
    print(f'Output directory: {out}',flush=True)
    print(f'ROS_DOMAIN_ID={os.environ["ROS_DOMAIN_ID"]}, GZ_PARTITION={os.environ["GZ_PARTITION"]}',flush=True)

    def write_report():
        (out/'report.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')

    def launch(name,command):
        f=(out/f'{name}.log').open('w')
        try:
            proc=subprocess.Popen(command,stdout=f,stderr=subprocess.STDOUT,start_new_session=True,env=os.environ.copy())
        finally:
            f.close()
        jobs[name]=proc
        print(f'Started {name} (PID {proc.pid}); log={name}.log',flush=True)
        return proc

    def stop(name):
        proc=jobs.pop(name,None)
        if proc is None:return
        # ROS launch handles SIGINT gracefully; subsequent signals affect only this group.
        for sig,limit in ((signal.SIGINT,12),(signal.SIGTERM,5),(signal.SIGKILL,3)):
            try: os.killpg(proc.pid,sig)
            except ProcessLookupError: break
            try: proc.wait(timeout=limit)
            except subprocess.TimeoutExpired: continue
            # Ensure any children of the original group also stop.
            try: os.killpg(proc.pid,0)
            except ProcessLookupError: break
        print(f'Stopped {name}',flush=True)

    def check_jobs():
        for name,proc in jobs.items():
            if proc.poll() is not None:
                raise RuntimeError(f'{name} exited with code {proc.returncode}; see {name}.log')

    try:
        # Fail explicitly before ROS startup if the terminal cannot use DDS sockets.
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            sock.bind(('127.0.0.1',0))
        if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            raise RuntimeError('The existing Gazebo launch expects a graphical Ubuntu session.')
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
        from rclpy.time import Time
        from action_msgs.msg import GoalStatus
        from controller_manager_msgs.srv import ListControllers
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from lifecycle_msgs.srv import GetState
        from nav_msgs.msg import OccupancyGrid, Odometry
        from nav2_msgs.action import NavigateToPose
        from nav2_msgs.srv import ManageLifecycleNodes
        from rclpy.duration import Duration
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan, JointState
        from tf2_ros import Buffer, TransformListener
        import yaml

        layout=yaml.safe_load((ROOT/'config/sim_layout.yaml').read_text())
        bounds=floor_odom_bounds(layout)
        floor_goal_margin=float(layout['floor_goal_margin'])
        floor_abort_margin=float(layout['floor_abort_margin'])
        report['floor_goal_margin_m']=floor_goal_margin
        report['floor_abort_margin_m']=floor_abort_margin
        stop_cfg=yaml.safe_load((ROOT/'config/nav2_robot1.yaml').read_text())['collision_monitor']['ros__parameters']['PolygonStop']
        stop_polygon=yaml.safe_load(stop_cfg['points'])
        stop_min_points=int(stop_cfg['min_points'])
        report['robot1_spawn_world']=layout['robot1_spawn']
        report['floor_odom_bounds']=bounds

        rclpy.init(args=[]); initialized=True
        node=Node('robocon_autotest',namespace='robot1',parameter_overrides=[Parameter('use_sim_time',value=True)],
                  cli_args=['--ros-args','-r','/tf:=/robot1/tf','-r','/tf_static:=/robot1/tf_static'])
        latest={}; count={}; last_rx={}; clock_times=[]; odom_length=0.; last_odom=None

        def receive(key,msg):
            nonlocal odom_length,last_odom
            latest[key]=msg; count[key]=count.get(key,0)+1; last_rx[key]=time.monotonic()
            if key=='clock':
                clock_times.append(msg.clock.sec*10**9+msg.clock.nanosec)
                if len(clock_times)>10: del clock_times[:-10]
            if key=='odom':
                pos=msg.pose.pose.position; cur=(pos.x,pos.y)
                if last_odom is not None: odom_length+=math.dist(cur,last_odom)
                last_odom=cur

        def sub(typ,topic,key,qos):
            return node.create_subscription(typ,topic,lambda msg:receive(key,msg),qos)
        mapq=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions=[sub(Clock,'/clock','clock',qos_profile_sensor_data),
            sub(LaserScan,NS+'/scan','scan',qos_profile_sensor_data),
            sub(Odometry,NS+'/diff_drive_controller/odom','odom',qos_profile_sensor_data),
            sub(OccupancyGrid,NS+'/map','map',mapq),
            sub(PoseWithCovarianceStamped,NS+'/amcl_pose','amcl',10),
            sub(JointState,NS+'/joint_states','joints',qos_profile_sensor_data)]
        buffer=Buffer(node=node); listener=TransformListener(buffer,node,spin_thread=False)
        nav=ActionClient(node,NavigateToPose,NS+'/navigate_to_pose')
        initial_pub=node.create_publisher(PoseWithCovarianceStamped,NS+'/initialpose',10)

        def spin():
            check_jobs(); rclpy.spin_once(node,timeout_sec=.15)
        def wait_for(pred,seconds,label):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                spin()
                if pred(): return
            raise TimeoutError(f'Timed out: {label}')
        def pose(parent='robot1/map',child='robot1/base_footprint'):
            try:
                t=buffer.lookup_transform(parent,child,Time()).transform
                return (t.translation.x,t.translation.y,yaw_of(t.rotation))
            except Exception:return None
        def scan_ready(key,expected_height):
            scan=latest.get(key)
            if not scan or not any(math.isfinite(v) and scan.range_min<=v<=scan.range_max for v in scan.ranges):
                return False
            try:
                tf=buffer.lookup_transform('robot1/base_footprint',scan.header.frame_id,Time()).transform
                return abs(tf.translation.z-expected_height)<.005
            except Exception:
                return False
        def lift_ready():
            return (time.monotonic()-last_rx.get('joints',0.)<2.0 and
                    is_travel_position(lift_position(latest.get('joints'),'robot1')) and
                    slide_position(latest.get('joints'),'robot1') is not None and
                    abs(slide_position(latest.get('joints'),'robot1')-SLIDE_EXTENDED)<=.01)
        def sim_ready():
            return bool(latest.get('odom') and len(set(clock_times))>=2 and pose('robot1/odom') and
                        scan_ready('scan',.175) and lift_ready())
        def call_service(typ,name,req,response_timeout=20):
            client=node.create_client(typ,name)
            try:
                wait_for(client.service_is_ready,30,name+' discovery')
                future=client.call_async(req)
                wait_for(future.done,response_timeout,name+' response')
                return future.result()
            finally:node.destroy_client(client)
        def state(name):
            return call_service(GetState,NS+'/'+name+'/get_state',GetState.Request()).current_state.label
        def wait_active(names):
            deadline=time.monotonic()+args.startup_timeout
            for name in names:
                while state(name)!='active':
                    if time.monotonic()>=deadline:
                        raise TimeoutError(f'{name} did not become active')
                    spin()
        def wait_action():
            # Discovery of an action server is not proof that it is activated.
            wait_active(NAV_NODES)
            wait_for(nav.server_is_ready,args.startup_timeout,'active NavigateToPose server')
        def scan_summary(key='scan'):
            scan=latest[key]
            tr=buffer.lookup_transform('robot1/base_footprint',scan.header.frame_id,Time()).transform
            return {'samples':len(scan.ranges),'frame':scan.header.frame_id,'height_m':tr.translation.z,'range_min_m':scan.range_min,
                    'range_max_m':scan.range_max,
                    'finite_in_range':sum(math.isfinite(v) and scan.range_min<=v<=scan.range_max for v in scan.ranges),
                    'positive_infinity':sum(v==math.inf for v in scan.ranges),
                    'invalid_or_below_min':sum(math.isnan(v) or v<scan.range_min or
                                               (math.isfinite(v) and v>scan.range_max) for v in scan.ranges)}
        def stop_zone_summary():
            scan=latest.get('scan')
            if scan is None or time.monotonic()-last_rx.get('scan',0.)>1.0:
                return None
            try:
                tr=buffer.lookup_transform('robot1/base_footprint',scan.header.frame_id,Time()).transform
            except Exception:
                return None
            return scan_stop_zone(scan,(tr.translation.x,tr.translation.y,yaw_of(tr.rotation)),stop_polygon,stop_min_points)
        def select_goal(m,current,stage,*,far,clearance,previous=(),explore=False):
            # A 2-D horizontal scan cannot detect a drop at the arena floor edge.
            # Keep simulation test destinations within the known floor in odom.
            # This does not add fake walls/measurements to SLAM.
            transform=pose('robot1/odom','robot1/map')
            if transform is None:
                raise RuntimeError('No map->odom coordinate conversion for test goal')
            tx,ty,angle=transform
            ca,sa=math.cos(angle),math.sin(angle)
            xmin,xmax,ymin,ymax=bounds
            margin=max(clearance,floor_goal_margin)
            def within_floor(x,y):
                ox=tx+ca*x-sa*y
                oy=ty+sa*x+ca*y
                return ((ox>=xmin+margin)&(ox<=xmax-margin)&
                        (oy>=ymin+margin)&(oy<=ymax-margin))
            for near in (.8,.45):
                info={'stage':stage,'near_m':near}
                diag={}
                goal=choose_goal(m,current[:2],near=near,far=far,clearance=clearance,
                                 previous=previous,explore=explore,allowed=within_floor,
                                 diagnostics=diag)
                info.update(diag)
                report.setdefault('goal_selection',[]).append(info)
                print(f'{stage} goal selection: {json.dumps(info)}',flush=True)
                if goal is not None:
                    return goal
            return None
        def map_summary():
            m=latest['map']; known=sum(v>=0 for v in m.data)
            free=sum(0<=v<=20 for v in m.data)
            return {'width_cells':m.info.width,'height_cells':m.info.height,'resolution_m':m.info.resolution,
                    'known_cells':known,'known_area_m2':round(known*m.info.resolution**2,3),
                    'free_cells':free,'occupied_or_uncertain_cells':known-free,
                    'unknown_cells':len(m.data)-known,
                    'origin_xy':[m.info.origin.position.x,m.info.origin.position.y],
                    'frame':m.header.frame_id}
        def send_goal(goal,stage):
            if not lift_ready():raise RuntimeError('Lift not in verified travel pose; navigation blocked')
            start=pose(); d0=odom_length; t0=time.monotonic()
            initial_zone=stop_zone_summary()
            odom_pose=pose('robot1/odom')
            if odom_pose is None or floor_margin(bounds,*odom_pose[:2])<floor_abort_margin:
                outcome={'goal':goal,'start':start,'success':False,'cancel_reason':'floor_boundary_margin'}
                print(f'{stage}: {json.dumps(outcome)}',flush=True); return outcome
            if initial_zone and initial_zone['blocked']:
                outcome={'goal':goal,'start':start,'status':'BLOCKED','success':False,
                         'cancel_reason':'stop_zone_already_blocked','stop_zone_at_start':initial_zone}
                print(f'{stage}: {json.dumps(outcome)}',flush=True); return outcome
            request=NavigateToPose.Goal(); request.pose.header.frame_id='robot1/map'
            request.pose.header.stamp=node.get_clock().now().to_msg()
            request.pose.pose.position.x,request.pose.pose.position.y=goal[:2]
            request.pose.pose.orientation.z=math.sin(goal[2]/2); request.pose.pose.orientation.w=math.cos(goal[2]/2)
            print(f'{stage}: sending goal x={goal[0]:.2f} y={goal[1]:.2f}',flush=True)
            future=nav.send_goal_async(request); wait_for(future.done,15,'goal acknowledgement')
            handle=future.result()
            if not handle.accepted:
                return {'goal':goal,'start':start,'status':'REJECTED','success':False}
            result=handle.get_result_async()
            # Avoid driving indefinitely if wheel odometry advances while the
            # estimated map pose stays nearly fixed (slip/stuck/localization fault).
            checkpoint=start
            checkpoint_distance=d0
            cancel_reason=None
            deadline=time.monotonic()+args.goal_timeout
            blocked_since=None; first_blocked_zone=None; last_zone_check=0.
            while not result.done():
                spin()
                if result.done():break
                if not lift_ready():
                    cancel_reason='lift_not_clear_of_scan'
                    break
                now=time.monotonic()
                if now-last_zone_check>=.2:
                    last_zone_check=now
                    zone=stop_zone_summary()
                    if zone and zone['blocked']:
                        if first_blocked_zone is None:
                            first_blocked_zone=zone
                            print(f'{stage}: scan returns within stop zone: {json.dumps(zone)}',flush=True)
                        if blocked_since is None:blocked_since=now
                        elif now-blocked_since>=2.0:
                            cancel_reason='stop_zone_blocked_during_goal'
                            break
                    else:blocked_since=None
                odom_pose=pose('robot1/odom')
                if odom_pose is None or floor_margin(bounds,*odom_pose[:2])<floor_abort_margin:
                    cancel_reason='floor_boundary_margin'
                    break
                current=pose()
                if current and checkpoint:
                    map_progress=math.dist(current[:2],checkpoint[:2])
                    if map_progress>=.20:
                        checkpoint=current; checkpoint_distance=odom_length
                    elif odom_length-checkpoint_distance>=1.0:
                        cancel_reason='wheel_odometry_without_map_progress'
                        break
                if time.monotonic()>=deadline:
                    cancel_reason='goal_timeout'
                    break
            if cancel_reason:
                print(f'{stage}: cancelling goal ({cancel_reason})',flush=True)
                cancel=handle.cancel_goal_async()
                wait_for(cancel.done,15,'goal cancellation acknowledgement')
                wait_for(result.done,15,'goal cancellation completion')
            status=result.result().status
            end=pose(); error=math.dist(goal[:2],end[:2]) if end else None
            yaw_error=abs(math.atan2(math.sin(goal[2]-end[2]),math.cos(goal[2]-end[2]))) if end else None
            displacement=math.dist(start[:2],end[:2]) if start and end else None
            distance=odom_length-d0
            passed=(cancel_reason is None and status==GoalStatus.STATUS_SUCCEEDED and error is not None and error<=.35 and
                    yaw_error is not None and yaw_error<=.35 and displacement is not None and displacement>=.20 and distance>=.20)
            outcome={'goal':goal,'start':start,'end':end,'action_status':int(status),'position_error_m':error,
                     'yaw_error_rad':yaw_error,'tf_displacement_m':displacement,'wheel_distance_m':distance,
                     'elapsed_wall_s':round(time.monotonic()-t0,2),'success':passed,'cancel_reason':cancel_reason,
                     'stop_zone_at_start':initial_zone,'first_blocked_scan':first_blocked_zone}
            print(json.dumps(outcome),flush=True); return outcome

        print('\n=== Stage 1: Gazebo ===',flush=True)
        report['simulation']='RUNNING'; write_report()
        launch('gazebo',['ros2','launch',str(ROOT/'launch/competition_safe.launch.py'),'spawn_mode:=mapping','start_slam:=false','start_navigation:=false'])
        wait_for(sim_ready,args.startup_timeout,'clock / one LiDAR at 0.175 m / parked lift / odometry / TF')
        ctr=call_service(ListControllers,NS+'/controller_manager/list_controllers',ListControllers.Request())
        active={x.name for x in ctr.controller if x.state=='active'}
        if not {'diff_drive_controller','joint_state_broadcaster','gripper_slide_controller'}<=active:
            raise RuntimeError(f'Drive controllers inactive: {active}')
        report['simulation']='PASS'; report['active_controllers']=sorted(active); report['initial_scan']=scan_summary(); report['lift_travel_position_m']=lift_position(latest.get('joints'),'robot1'); report['gripper_slide_position_m']=slide_position(latest.get('joints'),'robot1'); report['spawn_mode']='mapping'; report['initial_stop_zone']=stop_zone_summary(); write_report()
        print(f'Initial stop zone: {json.dumps(report["initial_stop_zone"])}',flush=True)

        print('\n=== Stage 2: Live SLAM ===',flush=True)
        report['mapping']='RUNNING'; write_report()
        launch('slam',['ros2','launch',str(ROOT/'launch/slam_robot1.launch.py')])
        wait_for(lambda: latest.get('map') is not None and pose() is not None,args.startup_timeout,'live map and SLAM map->odom')
        wait_active(('slam_toolbox',))
        if args.rviz: launch('rviz',['ros2','launch','robocon2027_competition_simulator','rviz_robot1.launch.py','rviz_config:='+str(ROOT/'sim/robot1_slam.rviz')])
        # Use the actual evolving SLAM grid to pick reachable free-space exploration goals.
        launch('online_nav',['ros2','launch',str(ROOT/'launch/nav_robot1.launch.py'),'localize:=false'])
        previous=[]
        try:
            wait_action()
            # Wait for a fresh SLAM publication after navigation has activated.
            map_count=count.get('map',0)
            wait_for(lambda:count.get('map',0)>map_count,args.startup_timeout,'fresh SLAM map')
            for i in range(args.mapping_goals):
                current=pose(); m=latest.get('map')
                if current is None or m is None:break
                goal=select_goal(m,current,f'Explore {i+1}',far=2.8,clearance=.70,previous=previous,explore=True)
                if goal is None: print('No further conservative free-space mapping goal.',flush=True); break
                previous.append(goal[:2]); report['exploration_goals'].append(send_goal(goal,f'Explore {i+1}'))
                write_report()
                if report['exploration_goals'][-1].get('cancel_reason') in MOTION_FAULTS:
                    report['errors'].append('Motion/SLAM, lift, stop-zone or floor boundary fault: stopped exploration')
                    break
                # Give the simulated scanner and SLAM map publisher time to integrate new views.
                end=time.monotonic()+3
                while time.monotonic()<end:spin()
        except Exception as exc:
            report['errors'].append(f'Online exploration incomplete: {exc}')
            print(report['errors'][-1],flush=True)
        finally:stop('online_nav')
        # Allow the drive-command watchdog to expire before recording last SLAM pose.
        end=time.monotonic()+2
        while time.monotonic()<end:spin()
        # Save only newly produced map data. No use of the pre-existing map file.
        map_pose=pose()
        if map_pose is None:raise RuntimeError('Lost SLAM pose before map saving')
        report['map']=map_summary(); report['slam_end_pose']=map_pose
        with (out/'save_map.log').open('w') as f:
            saved=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-t',NS+'/map','-f',str(out/'robot1_map'),'--fmt','pgm',
                '--ros-args','-p','map_subscribe_transient_local:=true','-p','save_map_timeout:=15.0'],stdout=f,stderr=subprocess.STDOUT,timeout=40,check=False)
        mapfile=out/'robot1_map.yaml'; imagefile=out/'robot1_map.pgm'
        if saved.returncode or not mapfile.is_file() or not imagefile.is_file() or not imagefile.stat().st_size:
            raise RuntimeError('Map save failed; see save_map.log')
        meta=yaml.safe_load(mapfile.read_text())
        report['map']['file']=str(mapfile); report['map']['saved_resolution_m']=meta.get('resolution')
        report['mapping']='PASS' if any(x.get('success') for x in report['exploration_goals']) else 'PARTIAL_STATIC_MAP'
        write_report()
        stop('slam')  # Never run SLAM and AMCL map->odom at the same time.

        if args.mapping_only:
            report['navigation']='SKIPPED_MAPPING_ONLY'
            write_report()
            return 0 if report['mapping']=='PASS' and not report['errors'] else 1

        if any(g.get('cancel_reason') in MOTION_FAULTS for g in report['exploration_goals']):
            raise RuntimeError('Skipped saved-map navigation after motion/SLAM, lift, stop-zone or floor boundary fault')
        # save_map and stopping SLAM can block callbacks for several seconds.
        # Require fresh measured joint feedback before using the saved map.
        wait_for(lift_ready,min(args.startup_timeout,10.),'fresh lift travel pose for saved-map navigation')
        print('\n=== Stage 3: Offline navigation on new map ===',flush=True)
        report['navigation']='RUNNING'; write_report()
        latest.pop('amcl',None)
        latest.pop('map',None)
        # Recreate the subscription so a queued SLAM grid cannot be mistaken
        # for the newly loaded saved map.
        node.destroy_subscription(subscriptions[3])
        subscriptions[3]=sub(OccupancyGrid,NS+'/map','map',mapq)
        # Refresh action discovery when the online action server is replaced.
        nav.destroy(); nav=ActionClient(node,NavigateToPose,NS+'/navigate_to_pose')
        launch('offline_nav',['ros2','launch',str(ROOT/'launch/nav_robot1.launch.py'),f'map:={mapfile}','navigation_autostart:=false'])
        # The simulated robot was not reset. Seed AMCL from its last live SLAM pose, not Gazebo ground truth.
        wait_for(lambda: initial_pub.get_subscription_count()>0,args.startup_timeout,'AMCL initialpose subscriber')
        wait_active(('map_server','amcl'))
        wait_for(lambda:latest.get('map') is not None,args.startup_timeout,'map_server saved map')
        # Let the fresh AMCL TF listener receive live odometry before seeding.
        end=time.monotonic()+1.5
        while time.monotonic()<end:spin()
        estimate=PoseWithCovarianceStamped(); estimate.header.frame_id='robot1/map'
        estimate.pose.pose.position.x,estimate.pose.pose.position.y=map_pose[:2]
        estimate.pose.pose.orientation.z=math.sin(map_pose[2]/2); estimate.pose.pose.orientation.w=math.cos(map_pose[2]/2)
        estimate.pose.covariance[0]=.10; estimate.pose.covariance[7]=.10; estimate.pose.covariance[35]=.08
        old_count=count.get('amcl',0)
        for _ in range(3):
            # A slightly older timestamp avoids AMCL extrapolating into future odometry.
            estimate.header.stamp=(node.get_clock().now()-Duration(seconds=.25)).to_msg(); initial_pub.publish(estimate)
            end=time.monotonic()+.5
            while time.monotonic()<end:spin()
            if count.get('amcl',0)>old_count:break
        def amcl_tf_ready():
            if count.get('amcl',0)<=old_count:return False
            try:
                tf=buffer.lookup_transform('robot1/map','robot1/odom',Time())
                return (Time.from_msg(tf.header.stamp,clock_type=node.get_clock().clock_type).nanoseconds >=
                        Time.from_msg(estimate.header.stamp,clock_type=node.get_clock().clock_type).nanoseconds and pose() is not None)
            except Exception:return False
        wait_for(amcl_tf_ready,args.startup_timeout,'fresh AMCL map->odom transform on saved map')
        print('AMCL pose and TF ready; activating navigation lifecycle',flush=True)
        report['amcl_ready_before_navigation']=True; write_report()
        req=ManageLifecycleNodes.Request(); req.command=ManageLifecycleNodes.Request.STARTUP
        response=call_service(ManageLifecycleNodes,NS+'/lifecycle_manager_navigation/manage_nodes',req,response_timeout=60)
        if not response or not response.success:raise RuntimeError('Nav2 lifecycle STARTUP failed after AMCL TF became ready')
        wait_action()
        current=pose(); m=latest.get('map')
        goal=select_goal(m,current,'Saved-map test',far=1.8,clearance=.70)
        if goal is None:raise RuntimeError('No conservative free-space navigation goal on saved map (see goal_selection diagnostics)')
        report['navigation_result']=send_goal(goal,'Saved-map test')
        report['navigation']='PASS' if report['navigation_result']['success'] else 'FAIL'
        write_report()
        # Independent checks of runtime lifecycle states and actual velocity topic interfaces.
        with (out/'check_nav.log').open('w') as f:
            checked=subprocess.run([sys.executable,str(ROOT/'check.py'),'nav','--seconds','10'],stdout=f,stderr=subprocess.STDOUT,timeout=25,check=False)
        report['live_interfaces_check']='PASS' if checked.returncode==0 else 'FAIL'
        if checked.returncode!=0:report['navigation']='FAIL'
    except KeyboardInterrupt:
        report['errors'].append('Stopped by user')
    except Exception as exc:
        report['errors'].append(str(exc)); print(f'ERROR: {exc}',file=sys.stderr,flush=True)
    finally:
        for stage in ('simulation','mapping','navigation'):
            if report[stage]=='RUNNING':report[stage]='FAIL'
        for name in reversed(list(jobs)):stop(name)
        if nav is not None:nav.destroy()
        if node is not None:node.destroy_node()
        if initialized:rclpy.shutdown()
        write_report()
        print(f'\nSimulation={report["simulation"]}; Mapping={report["mapping"]}; Navigation={report["navigation"]}',flush=True)
        print(f'Report: {out / "report.json"}',flush=True)
    return 0 if all(report[x]=='PASS' for x in ('simulation','mapping','navigation')) else 1


if __name__=='__main__':
    sys.exit(main())
