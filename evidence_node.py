#!/usr/bin/env python3
"""Evaluation-only recorder: videos plus Gazebo ground truth.

Never publishes anything, so ground truth cannot leak into perception/control.
Outputs in --out: overview.mp4, robot_view.mp4, ground_truth.csv, vision.csv.
"""
import argparse
import csv
import json
import math
import signal
from pathlib import Path
import cv2

FPS=10.
TRACKED=('robot1','mission_red_block','mission_blue_decoy')


def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class Video:
    """Constant-rate video in simulation time (repeats frames over gaps)."""
    def __init__(self,path):self.path=str(path);self.writer=None;self.next=None
    def add(self,stamp,image,label):
        image=image.copy();cv2.putText(image,label,(8,image.shape[0]-10),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1,cv2.LINE_AA)
        if self.writer is None:
            self.writer=cv2.VideoWriter(self.path,cv2.VideoWriter_fourcc(*'mp4v'),FPS,(image.shape[1],image.shape[0]));self.next=stamp
        while self.next<=stamp:self.writer.write(image);self.next+=1/FPS
    def close(self):
        if self.writer is not None:self.writer.release()


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    import gz.transport13 as gz
    from gz.msgs10.pose_v_pb2 import Pose_V
    from cv_bridge import CvBridge
    rclpy.init(args=[]);node=Node('evidence_recorder');bridge=CvBridge()
    signal.signal(signal.SIGTERM,signal.getsignal(signal.SIGINT))
    videos={k:Video(a.out/f'{k}.mp4') for k in ('overview','robot_view')}
    gf=(a.out/'ground_truth.csv').open('w',newline='');gt=csv.writer(gf);gt.writerow(['sim_time','object','x','y','z','yaw'])
    vf=(a.out/'vision.csv').open('w',newline='');vis=csv.writer(vf);vis.writerow(['sim_time','color','x_base','y_base','z_base','valid_depth_pixels'])
    last={}
    def image(key,m):
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        videos[key].add(t,bridge.imgmsg_to_cv2(m,desired_encoding='bgr8'),f'sim t={t:.1f}s')
    def poses(m):
        s=m.header.stamp.sec+m.header.stamp.nsec*1e-9
        for t in m.pose:
            name=t.name
            if name not in TRACKED:continue
            if s-last.get(name,-1.)<.1:continue
            last[name]=s;v=t.position;gt.writerow([f'{s:.3f}',name,f'{v.x:.4f}',f'{v.y:.4f}',f'{v.z:.4f}',f'{yaw(t.orientation):.4f}'])
    def detections(m):
        d=json.loads(m.data)
        for r in d['detections']:vis.writerow([f"{d['stamp']:.3f}",r['color'],*[f'{v:.4f}' for v in r['center_base_m']],r['valid_depth_pixels']])
    subs=[node.create_subscription(Image,'/mission/overview/image',lambda m:image('overview',m),qos_profile_sensor_data),
          node.create_subscription(Image,'/robot1/vision/annotated',lambda m:image('robot_view',m),qos_profile_sensor_data),
          node.create_subscription(String,'/robot1/vision/detections',detections,10)]
    # The ROS bridge drops entity names, so read poses from Gazebo directly.
    gz_node=gz.Node();gz_node.subscribe(Pose_V,'/world/robocon2027/dynamic_pose/info',poses)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        gz_node.unsubscribe('/world/robocon2027/dynamic_pose/info')
        for v in videos.values():v.close()
        gf.close();vf.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
