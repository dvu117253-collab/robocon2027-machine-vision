#!/usr/bin/env python3
"""Read-only live diagnostic: does not publish commands, poses, or transforms."""
import argparse
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from controller_manager_msgs.srv import ListControllers
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, JointState
from park_lift import lift_position, is_travel_position
from tf2_ros import Buffer, TransformListener

ROBOT = '/robot1'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase', choices=['sim', 'slam', 'nav'])
    parser.add_argument('--seconds', type=float, default=12)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('--seconds must be positive')
    rclpy.init(args=[])
    node = Node('robocon_readiness_check', namespace='robot1', cli_args=[
        '--ros-args', '-r', '/tf:=/robot1/tf', '-r', '/tf_static:=/robot1/tf_static'])
    msgs, counts, clock_values = {}, {}, []
    failures = []

    def record(key, msg):
        msgs[key] = msg
        counts[key] = counts.get(key, 0) + 1
        if key == 'clock':
            clock_values.append(msg.clock.sec * 10**9 + msg.clock.nanosec)

    def sub(type_, topic, key, qos):
        return node.create_subscription(type_, topic, lambda msg: record(key,msg), qos)

    map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subs = [sub(Clock, '/clock', 'clock', qos_profile_sensor_data),
            sub(LaserScan, ROBOT+'/scan', 'scan', qos_profile_sensor_data),
            sub(Odometry, ROBOT+'/diff_drive_controller/odom', 'odom', qos_profile_sensor_data),
            sub(OccupancyGrid, ROBOT+'/map', 'map', map_qos),
            sub(JointState, ROBOT+'/joint_states', 'joints', qos_profile_sensor_data)]
    tfbuffer = Buffer()
    listener = TransformListener(tfbuffer, node, spin_thread=False)
    controllers = node.create_client(ListControllers, ROBOT+'/controller_manager/list_controllers')
    state_names = []
    if args.phase == 'slam':
        state_names = ['slam_toolbox']
    elif args.phase == 'nav':
        state_names = ['map_server','amcl','planner_server','controller_server','smoother_server',
                       'behavior_server','velocity_smoother','collision_monitor','bt_navigator']
    state_clients = {name:node.create_client(GetState, ROBOT+'/'+name+'/get_state') for name in state_names}
    nav = ActionClient(node, NavigateToPose, ROBOT+'/navigate_to_pose') if args.phase == 'nav' else None
    pending = {}
    t0 = time.monotonic()
    try:
        while time.monotonic()-t0 < args.seconds:
            for name, client in [('controllers',controllers), *state_clients.items()]:
                if name not in pending and client.service_is_ready():
                    pending[name] = client.call_async(ListControllers.Request() if name=='controllers' else GetState.Request())
            rclpy.spin_once(node, timeout_sec=0.2)

        def check(ok, label, detail=''):
            print(f"{'PASS' if ok else 'FAIL'} | {label}" + (f' | {detail}' if detail else ''))
            if not ok:
                failures.append(label)

        def result(key):
            f = pending.get(key)
            return f.result() if f and f.done() and not f.exception() else None

        print(f'Phase: {args.phase}  |  sampled {time.monotonic()-t0:.1f}s')
        check(len(set(clock_values)) > 1, '/clock advancing', f'{counts.get("clock",0)} messages')
        scan = msgs.get('scan')
        valid = sum(math.isfinite(x) and scan.range_min <= x <= scan.range_max for x in scan.ranges) if scan else 0
        check(scan is not None and valid > 0, '/robot1/scan', f'{counts.get("scan",0)} messages; {valid} finite in-range readings; frame={scan.header.frame_id if scan else "none"}')
        odom = msgs.get('odom')
        check(odom is not None and odom.header.frame_id=='robot1/odom' and odom.child_frame_id=='robot1/base_footprint',
              'wheel odometry frames', f'{odom.header.frame_id} -> {odom.child_frame_id}' if odom else 'no data')
        c = result('controllers')
        active = {item.name for item in c.controller if item.state == 'active'} if c else set()
        check({'joint_state_broadcaster','diff_drive_controller'} <= active,'drive controllers active',', '.join(sorted(active)) or 'no response')

        def tf_check(parent, child):
            try:
                tr = tfbuffer.lookup_transform(parent,child,Time())
                p=tr.transform.translation
                check(True,f'TF {parent} -> {child}',f'xyz=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')
            except Exception as e:
                check(False,f'TF {parent} -> {child}',str(e))

        tf_check('robot1/odom','robot1/base_footprint')
        if scan:
            tf_check('robot1/base_footprint',scan.header.frame_id)
        if scan:
            try:
                height=tfbuffer.lookup_transform('robot1/base_footprint',scan.header.frame_id,Time()).transform.translation.z
                check(abs(height-.175)<.005,'single LiDAR scan height',f'{height:.3f} m (expected 0.175 m)')
            except Exception as exc:
                check(False,'single LiDAR TF',str(exc))
        measured=lift_position(msgs.get('joints'),'robot1')
        check(is_travel_position(measured),'lift clear of scan plane',f'joint position={measured!r} m; minimum 0.09 m')
        if args.phase != 'sim':
            m = msgs.get('map')
            known = sum(v >= 0 for v in m.data) if m else 0
            total = len(m.data) if m else 0
            check(bool(m and total and known and m.header.frame_id == 'robot1/map'),'/robot1/map',
                  f'{m.info.width}x{m.info.height}; {m.info.resolution:.3f}m; known={100*known/total:.1f}%' if total else 'no map')
            tf_check('robot1/map','robot1/odom')
            tf_check('robot1/map','robot1/base_footprint')
            for name in state_names:
                state = result(name)
                label = state.current_state.label if state else 'no response'
                check(label=='active',f'lifecycle {name}',label)
        if nav:
            check(nav.server_is_ready(),'NavigateToPose action server')
            for topic in ('cmd_vel_nav','cmd_vel_smoothed','diff_drive_controller/cmd_vel'):
                topic = ROBOT+'/'+topic
                pubs = node.get_publishers_info_by_topic(topic)
                subs_info = node.get_subscriptions_info_by_topic(topic)
                types = {e.topic_type for e in [*pubs,*subs_info]}
                check(bool(pubs and subs_info) and types=={'geometry_msgs/msg/TwistStamped'},topic,
                      f'publishers={len(pubs)}; subscriptions={len(subs_info)}; types={sorted(types)}')
        print(f"\n{len(failures)} failed check(s)." if failures else '\nAll checks passed for this phase.')
        if args.phase == 'nav' and failures:
            print('If AMCL is not initialized, first set 2D Pose Estimate in RViz on the mapped free space.')
        return int(bool(failures))
    finally:
        if nav:
            nav.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as exc:
        print(f'Unable to run live ROS checks: {exc}', file=sys.stderr)
        sys.exit(2)
