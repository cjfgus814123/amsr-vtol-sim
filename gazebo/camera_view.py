#!/usr/bin/env python3
"""비전 노드가 그린 카메라 화면을 창으로 보여 준다. run_mission.sh가 부른다. 창을 닫아도 비행은 계속된다."""
import cv2, rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data as SENSOR

W = 'AMSR camera (/vision/dbg_image)'
rclpy.init(); node = rclpy.create_node('amsr_camera_view'); last = []
node.create_subscription(Image, '/vision/dbg_image', lambda m: last.__setitem__(slice(None), [m]), SENSOR)
cv2.namedWindow(W, cv2.WINDOW_NORMAL | cv2.WINDOW_FREERATIO); cv2.resizeWindow(W, 960, 720)    # 1280x960을 1024x1024로 눌러 보내므로 4:3으로 편다
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.03)
        if last: cv2.imshow(W, CvBridge().imgmsg_to_cv2(last.pop(), 'bgr8'))
        cv2.waitKey(1)
        if cv2.getWindowProperty(W, cv2.WND_PROP_VISIBLE) < 1: break
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
