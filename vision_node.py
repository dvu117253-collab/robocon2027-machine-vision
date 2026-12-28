#!/usr/bin/env python3
"""ROS 2 adapter for registered RGB-D machine vision in the training scene."""
import argparse
import json
import math
import time
import cv2
import numpy as np
from vision_core import detect_blocks,block_center_from_surface


def quat_rotate(q,p):
    v=np.array([q.x,q.y,q.z]); p=np.asarray(p,dtype=float)
    return p+2*np.cross(v,np.cross(v,p)+q.w*p)


def stamp_sec(msg):return msg.header.stamp.sec+1e-9*msg.header.stamp.nanosec


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--color',choices=['red','blue','yellow'],default='red');args=parser.parse_args()
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Image,CameraInfo
    from geometry_msgs.msg import PointStamped
    from std_msgs.msg import String
    from tf2_ros import Buffer,TransformListener
    from cv_bridge import CvBridge
    rclpy.init(args=[])
    node=Node('rgbd_block_vision',namespace='robot1',parameter_overrides=[Parameter('use_sim_time',value=True)],cli_args=['--ros-args','-r','/tf:=/robot1/tf','-r','/tf_static:=/robot1/tf_static'])
    base='robot1/base_footprint';optical='robot1/rgbd_optical_frame';buf=Buffer(node=node);listener=TransformListener(buf,node,spin_thread=False);bridge=CvBridge()
    recent={};last_pair=None;last_warn=0.
    subs=[]
    for topic,typ,key in [('/robot1/rgbd/image',Image,'rgb'),('/robot1/rgbd/depth_image',Image,'depth'),('/robot1/rgbd/camera_info',CameraInfo,'info')]:
        subs.append(node.create_subscription(typ,topic,lambda m,k=key:recent.update({k:m}),qos_profile_sensor_data))
    point_pub=node.create_publisher(PointStamped,'/robot1/vision/target',10)
    diag_pub=node.create_publisher(String,'/robot1/vision/detections',10)
    image_pub=node.create_publisher(Image,'/robot1/vision/annotated',qos_profile_sensor_data)
    node.get_logger().info('Vision awaiting synchronized RGB/depth/camera_info and camera optical TF')
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            if not all(k in recent for k in ('rgb','depth','info')):continue
            rgb,depth,info=(recent[k] for k in ('rgb','depth','info')); pair=(stamp_sec(rgb),stamp_sec(depth))
            if pair==last_pair or abs(pair[0]-pair[1])>.12:continue
            last_pair=pair
            try:
                bgr=bridge.imgmsg_to_cv2(rgb,desired_encoding='bgr8')
                dep=bridge.imgmsg_to_cv2(depth,desired_encoding='passthrough').astype(np.float32)
                if depth.encoding in ('16UC1','mono16'):dep*=.001
                elif depth.encoding!='32FC1':raise ValueError(f'Unsupported depth encoding: {depth.encoding}')
                if (info.width,info.height)!=(rgb.width,rgb.height):raise ValueError('Camera intrinsics resolution mismatch')
                transform=buf.lookup_transform(base,optical,Time()).transform
                translation=(transform.translation.x,transform.translation.y,transform.translation.z)
                found=detect_blocks(bgr,dep,info.k);rows=[];candidates=[]
                for d in found:
                    surface=quat_rotate(transform.rotation,d.surface_xyz)+translation
                    center=block_center_from_surface(surface,sensor_xy=translation[:2])
                    x,y,z=center
                    # Only objects in front and standing above the floor: painted zones/lines sit at z=0.
                    if not (.25<x<6. and .04<z<1.3):continue
                    row={'color':d.color,'center_base_m':list(center),'bbox':list(d.bbox),'valid_depth_pixels':d.valid_depth_pixels};rows.append(row)
                    u,v,w,h=d.bbox;cv2.rectangle(bgr,(u,v),(u+w,v+h),(0,255,0),2);cv2.putText(bgr,f'{d.color} {x:.2f}m',(u,max(15,v-4)),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,0),1)
                    if d.color==args.color:candidates.append(center)
                if candidates:
                    center=min(candidates,key=lambda c:math.hypot(c[0],c[1])); msg=PointStamped();msg.header.frame_id=base;msg.header.stamp=rgb.header.stamp
                    msg.point.x,msg.point.y,msg.point.z=center;point_pub.publish(msg)
                diag_pub.publish(String(data=json.dumps({'stamp':pair[0],'detections':rows,'target_color':args.color,'frame':base})))
                annotated=bridge.cv2_to_imgmsg(bgr,encoding='bgr8');annotated.header=rgb.header;image_pub.publish(annotated)
            except Exception as e:
                if time.monotonic()-last_warn>2.:node.get_logger().warning(str(e));last_warn=time.monotonic()
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
