#!/usr/bin/env python3
"""Explicit simulated referee start/stop and stationary gripper deployment.
Not a hardware safety controller or a full implementation of competition rules.
"""
import argparse
import json
import math
import os
import time

from park_lift import lift_position, slide_position, is_travel_position, SLIDE_EXTENDED

ROBOTS=('robot1','robot2')


def compact_ready(msg, robot):
    q=lift_position(msg,robot); slide=slide_position(msg,robot)
    return (is_travel_position(q) and abs(q-.12)<=.015 and slide is not None and abs(slide)<=.005)


def stationary(msg, robot):
    try:
        names=[f'{robot}/{side}_{end}_wheel_joint' for side in ('left','right') for end in ('front','rear')]
        values=[msg.velocity[msg.name.index(name)] for name in names]
        return all(math.isfinite(v) and abs(v)<.10 for v in values)
    except (ValueError,IndexError,AttributeError):
        return False


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=['ready','start','stop','deploy','retract'])
    p.add_argument('--robot',choices=ROBOTS,default='robot1')
    p.add_argument('--timeout',type=float,default=None,help='Readiness feedback timeout in seconds')
    args=p.parse_args()
    if args.timeout is not None and args.timeout<=0:p.error('timeout must be positive')
    import rclpy
    from controller_manager_msgs.srv import ListControllers, SwitchController
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String, Float64MultiArray
    from std_srvs.srv import Trigger
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(args=[])
    node=rclpy.create_node('local_match_control')
    latest={}; last_rx={}; scoreboard={}
    def recv(robot,msg):
        latest[robot]=msg; last_rx[robot]=time.monotonic()
    subs=[node.create_subscription(JointState,f'/{r}/joint_states',lambda msg,r=r:recv(r,msg),qos_profile_sensor_data) for r in ROBOTS]
    def score(msg):
        try:scoreboard.update(json.loads(msg.data)); scoreboard['_rx']=time.monotonic()
        except ValueError:pass
    subs.append(node.create_subscription(String,'/competition/scoreboard',score,10))
    def wait_for(pred,seconds,label):
        end=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.1)
            if pred():return
        raise RuntimeError(f'Timed out: {label}')
    def fresh(robot):return time.monotonic()-last_rx.get(robot,0.)<.5
    def call(typ,name,req):
        client=node.create_client(typ,name)
        try:
            wait_for(client.service_is_ready,8,name)
            settled=time.monotonic()+.5  # let the reply path connect, or the answer can be lost
            while time.monotonic()<settled:rclpy.spin_once(node,timeout_sec=.05)
            future=client.call_async(req); wait_for(future.done,10,name+' response')
            return future.result()
        finally:node.destroy_client(client)
    def controllers(robot):
        r=call(ListControllers,f'/{robot}/controller_manager/list_controllers',ListControllers.Request())
        return {c.name:c.state for c in r.controller}
    def switch(robot,active):
        req=SwitchController.Request(); req.strictness=SwitchController.Request.STRICT
        req.activate_controllers=['diff_drive_controller'] if active else []
        req.deactivate_controllers=[] if active else ['diff_drive_controller']
        req.activate_asap=True; req.timeout.sec=5
        r=call(SwitchController,f'/{robot}/controller_manager/switch_controller',req)
        if not r.ok:raise RuntimeError(f'{robot}: {r.message}')
    def referee(action):
        r=call(Trigger,'/competition/'+action,Trigger.Request())
        if not r.success:raise RuntimeError(r.message)
    def running():return scoreboard.get('running') is True and time.monotonic()-scoreboard.get('_rx',0.)<1.
    try:
        if args.action in ('ready','start'):
            timeout=args.timeout if args.timeout is not None else (150 if args.action=='ready' else 15)
            print(f'Waiting for both joint_states and competition scoreboard (ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID","0")})...',flush=True)
            try:
                wait_for(lambda:all(fresh(r) for r in ROBOTS) and time.monotonic()-scoreboard.get('_rx',0.)<1.,timeout,'joint feedback and scoreboard')
            except RuntimeError as exc:
                missing=[f'/{r}/joint_states' for r in ROBOTS if not fresh(r)]
                if time.monotonic()-scoreboard.get('_rx',0.)>=1.:missing.append('/competition/scoreboard')
                raise RuntimeError(f'{exc}; missing/stale: {", ".join(missing)}. Check Gazebo launch log and ROS_DOMAIN_ID.') from exc
            if running() or scoreboard.get('elapsed_sec',1.)>0.:raise RuntimeError('Match already started; restart Gazebo to reset legal start poses')
            for r in ROBOTS:
                state=controllers(r)
                if (state.get('diff_drive_controller')!='inactive' or
                    not all(state.get(c)=='active' for c in ('joint_state_broadcaster','lift_position_controller','gripper_position_controller','gripper_slide_controller'))):
                    raise RuntimeError(f'{r}: expected competition setup, not mapping mode: {state}')
                if not fresh(r) or not compact_ready(latest[r],r) or not stationary(latest[r],r):
                    raise RuntimeError(f'{r}: compact/stationary setup not verified')
                print(f'{r}: compact lift={lift_position(latest[r],r):.3f} m, slide={slide_position(latest[r],r):.3f} m; drive inactive',flush=True)
            if args.action=='ready':
                print('Competition setup verified. Ready for simulated referee start.',flush=True);return 0
            referee('start')
            try:
                for r in ROBOTS:switch(r,True)
            except Exception:
                for r in ROBOTS:
                    try:
                        if controllers(r).get('diff_drive_controller')=='active':switch(r,False)
                    except Exception as e:node.get_logger().error(str(e))
                referee('stop'); raise
            print('Simulated match started; drive controllers activated. Grippers remain compact until deployed.')
        elif args.action=='stop':
            errors=[]
            for r in ROBOTS:
                try:
                    if controllers(r).get('diff_drive_controller')=='active':switch(r,False)
                except Exception as e:errors.append(str(e))
            referee('stop')
            if errors:raise RuntimeError('; '.join(errors))
            print('Simulated match stopped; drive controllers inactive. Restart Gazebo to reset poses.')
        else:
            r=args.robot; target=SLIDE_EXTENDED if args.action=='deploy' else 0.
            wait_for(lambda:fresh(r) and '_rx' in scoreboard,8,'joint feedback and scoreboard')
            if not running() or controllers(r).get('diff_drive_controller')!='active':
                raise RuntimeError('Start the simulated match first, using ./run.sh match-start')
            pub=node.create_publisher(Float64MultiArray,f'/{r}/gripper_slide_controller/commands',10)
            wait_for(lambda:pub.get_subscription_count()>0,5,'slide controller subscriber')
            deadline=time.monotonic()+8
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.1)
                if not running() or not fresh(r) or not stationary(latest[r],r) or not is_travel_position(lift_position(latest[r],r)):
                    # Halt the slide at its latest measured position if motion is interrupted.
                    pos=slide_position(latest.get(r),r)
                    if fresh(r) and pos is not None:pub.publish(Float64MultiArray(data=[pos]))
                    raise RuntimeError('Stopped deployment: robot must remain stationary, lift raised, match running')
                pos=slide_position(latest[r],r)
                if pos is not None and abs(pos-target)<=.005:
                    print(f'{r}: gripper slide verified at {pos:.3f} m');return 0
                pub.publish(Float64MultiArray(data=[target]))
            raise RuntimeError('Slide target not confirmed')
        return 0
    except Exception as e:
        node.get_logger().error(str(e));return 1
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__=='__main__':raise SystemExit(main())
