"""Nut dieu khien 1 robot: ros2 run robocon2027_robots robot_node --ros-args -p robot:=robot_TR_red
Tu dung khi het gio: bang diem /competition/scoreboard chuyen running -> false (het 180 s hoac /competition/stop); khong co bang diem thi tu dem MATCH giay (mac dinh 180).
Tham so: robot, start ('now' | 'topic' cho lenh /competition/start | so giay sim), plan, order. PERCEPT: 'sensor' (mac dinh: IMU + lidar + camera qua perceive_node) | 'gazebo' (toa do that, chi de so sanh)."""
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
    for k in filter(None, os.environ.get('DONE', '').split(',')):      # thu nghiem: cot Earth da co san o cac o nay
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
    t0 = float(st) if st.replace('.', '', 1).isdigit() else None        # so: giay sim (thu nghiem); 'now': ngay khi co odom; 'topic': cho lenh bat dau tran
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
        s = r.score if r.t - getattr(r, 't_score', -9.0) < 3.0 else None         # bang diem con song thi theo no, mat thi tu dem gio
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
            r.say('BAT DAU')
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
    # Cau noi Gazebo-ROS doi khi mat goi luc hai ben do tim nhau (nhieu tien trinh khoi dong cung luc) va 'diec' han mot topic.
    # Qua 2.5 s that (co cam bien: 8 s, vi Gazebo dung hinh lan dau cham) ma thieu du lieu, hoac tay nang khong nghe lenh -> tu mo them cau noi du phong; van thieu thi mo lai.
    link = {'p': None, 't': time.monotonic()}

    def missing():
        return [q for q, v in (('odom / imu', r.t0), ('joint_states', r.joints), ('vi tri khoi (lidar)', r.see.ready()),
                               ('lenh dieu khien', r.joints and abs(r.j('lift_joint') - r.L.p) < 0.05)) if not v]

    def alive():
        m = missing()
        if not m:
            chk.cancel()
        elif time.monotonic() - link['t'] > ((8.0 if r.sensing else 2.5) if link['p'] is None else 10.0):
            print(f'{name}: chua thong ' + ', '.join(m) + ' -> mo cau noi du phong', flush=True)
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
    except Exception:                       # bi dung giua chung luc dang cho du lieu
        if rclpy.ok():
            raise
    finally:
        unlink()


if __name__ == '__main__':
    main()
