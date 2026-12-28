"""Control node of one robot: ros2 run robocon2027_robots robot_node --ros-args -p robot:=robot_TR_red
Stops by itself at time-out: the scoreboard /competition/scoreboard changes running -> false (180 s elapsed or /competition/stop); without a scoreboard it counts MATCH seconds itself (default 180).
Parameters: robot, start ('now' | 'topic' waits for /competition/start | a number of sim seconds), plan, order. PERCEPT: 'sensor' (default: IMU + lidar + camera through perceive_node) | 'gazebo' (true positions, for comparison only)."""
import os
import signal
import subprocess
import sys
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from .strategy import TR, BR
from .percept import Truth
from .eyes import Eyes


def TOPICS(ns):
    if os.environ.get('PERCEPT', 'sensor') != 'gazebo':
        return [f'/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU', f'/{ns}/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                f'/{ns}/camera/image@sensor_msgs/msg/Image[gz.msgs.Image', f'/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                f'/{ns}/actuators@actuator_msgs/msg/Actuators]gz.msgs.Actuators']
    return [f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry', f'/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            f'/{ns}/actuators@actuator_msgs/msg/Actuators]gz.msgs.Actuators', '/world/robocon2027/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']


def build(name, plan='', order=''):
    team = 'blue' if name.endswith('blue') else 'red'
    kw = {}
    if '_TR_' in name and plan:
        kw['plan'] = plan.split(',')
    if '_BR_' in name and order:
        kw['order'] = order.split(',')
    r = (TR if '_TR_' in name else BR)(name, team, None, **kw)
    for k in filter(None, os.environ.get('DONE', '').split(',')):      # test: Earth columns already standing in these cells
        if '_BR_' in name:
            r.stage[k] = 1
    r.listen()
    if r.sensing:
        r.see = Eyes(r)
    else:
        from .world import Blocks
        r.see = Truth(r, Blocks(r, hz=25))
    return r


def main():
    rclpy.init()
    name = next((a.split(':=')[1] for a in sys.argv if a.startswith('robot:=')), None) or os.environ['ROBOT']
    e = os.environ
    r = build(name, e.get('PLAN', ''), e.get('ORDER', ''))
    st = e.get('START', '0')
    t0 = float(st) if st.replace('.', '', 1).isdigit() else None        # number: sim seconds (test); 'now': as soon as odometry arrives; 'topic': wait for the match start command
    r.tstart = t0 or 0.0

    def ready():
        if t0 is not None:
            return r.t >= t0
        return r.t0 is not None and (st == 'now' or bool((r.score or {}).get('running')))

    match = float(e.get('MATCH', 180.0))
    m = {'go': False, 'run': False}

    def over():
        if not m['go']:
            return False
        s = r.score if r.t - getattr(r, 't_score', -9.0) < 3.0 else None         # follow the scoreboard while it is alive, otherwise count the time ourselves
        if s and s.get('running'):
            m['run'] = True
            return False
        return m['run'] and s is not None and s.get('running') is False or r.t - r.tstart >= match

    def remain():
        s = r.score if r.t - getattr(r, 't_score', -9.0) < 3.0 else None
        return s['remaining_sec'] - (r.t - r.t_score) if s and s.get('running') and 'remaining_sec' in s else match - (r.t - r.tstart)
    r.remain = remain

    def boot():
        while not ready():
            yield
        if t0 is None:
            r.tstart = r.t
        m['go'] = True
        if t0 is None:
            r.say('START')
        r.miss = 0
        yield from r.until(r.see.ready, 20.0)
        yield from r.run()
    r.over = over
    r.tasks = [boot()]
    if e.get('TRACE') and e['TRACE'].split(',')[0] in name:
        from .debug import tracer
        r.tasks.append(tracer(r, e['TRACE'].split(',')))
    if e.get('WATCH'):
        from .debug import watcher
        from .debug import halted
        r.tasks += [watcher(r), halted(r)]
        if '_BR_' in r.robot and hasattr(r.see, 'rb'):
            from .debug import foes
            r.tasks.append(foes(r))
    r.always = r.tasks[1:]
    # The Gazebo-ROS bridge sometimes loses packets while the two sides discover each other (many processes starting at once) and stays 'deaf' on one topic.
    # After 2.5 s of real time (with sensors: 8 s, because Gazebo's first render is slow) without data, or if the lift does not react to commands -> open a backup bridge; if data is still missing, open it again.
    link = {'p': None, 't': time.monotonic()}

    def missing():
        return [q for q, v in (('odom / imu', r.t0), ('joint_states', r.joints), ('block positions (lidar)', r.see.ready()),
                               ('lenh dieu khien', r.joints and abs(r.j('lift_joint') - r.L.p) < 0.05)) if not v]

    def alive():
        m = missing()
        if not m:
            chk.cancel()
        elif time.monotonic() - link['t'] > ((8.0 if r.sensing else 2.5) if link['p'] is None else 10.0):
            print(f'{name}: not connected ' + ', '.join(m) + ' -> mo cau noi du phong', flush=True)
            unlink()
            link['p'] = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', *TOPICS(name)], start_new_session=True,
                                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            link['t'] = time.monotonic()

    def unlink():
        if link['p'] is not None:
            try:
                os.killpg(link['p'].pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
    chk = r.create_timer(0.25, alive)
    try:
        rclpy.spin(r)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:                       # stopped halfway while waiting for data
        if rclpy.ok():
            raise
    finally:
        unlink()


if __name__ == '__main__':
    main()
