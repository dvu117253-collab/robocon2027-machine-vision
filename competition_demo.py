#!/usr/bin/env python3
"""Interactive simulation-only walkthrough; starts/stops only its own ROS processes."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import random
import signal
import socket
import subprocess
import sys
import time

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
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--domain',type=int,default=None)
    p.add_argument('--startup-timeout',type=float,default=150)
    args=p.parse_args()
    if args.startup_timeout<=0:p.error('startup-timeout must be positive')
    if args.domain is not None and not 0<=args.domain<=101:p.error('domain must be 0..101')
    # Fail before launching anything when running inside a sandbox without ROS DDS.
    try:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:sock.bind(('127.0.0.1',0))
    except OSError as exc:
        print(f'Cannot start ROS/Gazebo: UDP bind unavailable ({exc}). Run ./run.sh demo in your normal Ubuntu terminal.',file=sys.stderr);return 2
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        print('A graphical Ubuntu terminal/session is required for the Gazebo walkthrough.',file=sys.stderr);return 2
    if not sys.stdin.isatty():
        print('Interactive terminal required: this demo pauses for your confirmation.',file=sys.stderr);return 2
    env=os.environ.copy();env['ROS_DOMAIN_ID']=str(args.domain if args.domain is not None else random.randint(40,80))
    env['GZ_PARTITION']=f'robocon-demo-{os.getpid()}'
    out=ROOT/'runs'/(datetime.now().strftime('%Y%m%d_%H%M%S')+f'_demo_{os.getpid()}');out.mkdir(parents=True)
    env['ROS_LOG_DIR']=str(out/'ros_logs')
    gazebo=None; helper=None; started=False
    def check_gazebo():
        if gazebo.poll() is not None:raise RuntimeError(f'Gazebo launch exited ({gazebo.returncode}); see {out}/gazebo.log')
    def step(action,*extra):
        nonlocal helper
        check_gazebo()
        helper=subprocess.Popen([sys.executable,str(ROOT/'match_control.py'),action,*extra],env=env,start_new_session=True)
        while helper.poll() is None:
            check_gazebo();time.sleep(.2)
        rc=helper.returncode; helper=None
        if rc:raise RuntimeError(f'match_control {action} failed (exit {rc}); see {out}/gazebo.log')
    try:
        print(f'Gazebo log: {out}/gazebo.log\nROS_DOMAIN_ID={env["ROS_DOMAIN_ID"]}, GZ_PARTITION={env["GZ_PARTITION"]}',flush=True)
        print('\n=== 1. Gazebo: compact competition setup ===',flush=True)
        with (out/'gazebo.log').open('w') as log:
            gazebo=subprocess.Popen(['ros2','launch',str(ROOT/'launch/competition_safe.launch.py'),'spawn_mode:=competition','start_slam:=false','start_navigation:=false'],stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        step('ready','--timeout',str(args.startup_timeout))
        print('\nObserve both compact robots in their Start/Retry Zones.',flush=True)
        input('Press Enter to simulate the referee start signal (Ctrl+C to abort): ')
        print('\n=== 2. Simulated referee start ===',flush=True)
        step('start');started=True
        input('Inspect the robots; press Enter to deploy robot1 gripper: ')
        print('\n=== 3. Deploy robot1 gripper ===',flush=True)
        step('deploy','--robot','robot1')
        print('Deployment verified. No navigation goals or velocity commands were sent.',flush=True)
        input('Observe Gazebo; press Enter to stop and close the demo: ')
        return 0
    except KeyboardInterrupt:
        print('\nDemo stopped by user.',flush=True);return 130
    except Exception as exc:
        print(f'ERROR: {exc}',file=sys.stderr,flush=True);return 1
    finally:
        if helper is not None:stop_process(helper);helper=None
        if started and gazebo is not None and gazebo.poll() is None:
            try:step('stop')
            except Exception as exc:print(f'Match stop: {exc}',file=sys.stderr)
            finally:
                if helper is not None:stop_process(helper)
        stop_process(gazebo)
        print(f'Logs: {out}',flush=True)

if __name__=='__main__':raise SystemExit(main())
