#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
YOLO 纸箱检测节点
=================

订阅 RealSense 彩色图像 → YOLO 推理 → 卡尔曼平滑 → 发布检测框像素坐标。

发布：``/box_data``  (std_msgs/Int32MultiArray, 长度 6)
      数据顺序为 [u, v, x1, y1, x2, y2]，其中 (u,v) 是框中心像素坐标；
      未检测到时 6 个元素全为 0（下游 display_image_node 据此判断无目标）。

参数（都可以在 launch 里覆盖）::

    ~model_path   权重文件路径，默认取本包目录下的 best.pt
    ~image_topic  输入图像话题，默认 /camera/color/image_raw
    ~box_topic    输出话题，默认 /box_data
    ~imgsz        推理分辨率，默认 480
    ~conf         置信度阈值，默认 0.5

相比最初版本的修正:
  1. **模型路径不再硬编码** ``/home/<用户名>/...``，改为脚本相对路径 + ROS 参数，
     换机器/换用户名都不会挂。
  2. **先 init_node 再建 Publisher**：rospy 要求节点初始化后才能解析话题名，
     原实现在 import 期就创建 Publisher，启动即报错。
  3. 权重文件缺失时给出明确报错并退出，而不是抛一大堆 traceback。
"""

import os
import sys

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Int32MultiArray


def default_model_path():
    """默认权重：<package>/best.pt（本脚本位于 <package>/scripts/ 下）。"""
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(pkg_dir, "best.pt")


class BoxTracker(object):
    """用 OpenCV 卡尔曼滤波平滑检测框，抑制 YOLO 的框抖动。"""

    def __init__(self):
        self.kalman = cv2.KalmanFilter(8, 4)
        self.initialized = False

        dt = 1.0
        # 状态转移矩阵：状态 = [x1, y1, x2, y2, vx1, vy1, vx2, vy2]
        self.kalman.transitionMatrix = np.eye(8, dtype=np.float32)
        for i in range(4):
            self.kalman.transitionMatrix[i, i + 4] = dt

        # 观测矩阵：只观测 4 个框坐标
        self.kalman.measurementMatrix = np.zeros((4, 8), dtype=np.float32)
        for i in range(4):
            self.kalman.measurementMatrix[i, i] = 1.0

        self.kalman.processNoiseCov = np.eye(8, dtype=np.float32) * 0.1
        self.kalman.measurementNoiseCov = np.eye(4, dtype=np.float32) * 0.5

    def reset(self):
        self.initialized = False

    def update(self, x1, y1, x2, y2):
        if not self.initialized:
            self.kalman.statePost = np.array(
                [x1, y1, x2, y2, 0, 0, 0, 0], dtype=np.float32).reshape(-1, 1)
            self.initialized = True
            return x1, y1, x2, y2

        self.kalman.predict()
        measurement = np.array([x1, y1, x2, y2], dtype=np.float32).reshape(-1, 1)
        self.kalman.correct(measurement)

        state = self.kalman.statePost
        return int(state[0]), int(state[1]), int(state[2]), int(state[3])


class YoloBoxTrackerNode(object):
    def __init__(self):
        self.model_path = rospy.get_param("~model_path", default_model_path())
        self.image_topic = rospy.get_param("~image_topic", "/camera/color/image_raw")
        self.box_topic = rospy.get_param("~box_topic", "/box_data")
        self.imgsz = int(rospy.get_param("~imgsz", 480))
        self.conf = float(rospy.get_param("~conf", 0.5))

        if not os.path.isfile(self.model_path):
            rospy.logfatal("找不到 YOLO 权重: %s （可用 ~model_path 指定）" % self.model_path)
            sys.exit(1)

        rospy.loginfo("加载 YOLO 权重: %s" % self.model_path)
        from ultralytics import YOLO
        self.model = YOLO(self.model_path)

        self.bridge = CvBridge()
        self.tracker = BoxTracker()
        self.pub = rospy.Publisher(self.box_topic, Int32MultiArray, queue_size=1)
        rospy.Subscriber(self.image_topic, Image, self.callback, queue_size=1)
        rospy.loginfo("YOLO 检测节点就绪: %s -> %s (imgsz=%d, conf=%.2f)"
                      % (self.image_topic, self.box_topic, self.imgsz, self.conf))

    def callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as exc:                       # noqa: BLE001
            rospy.logwarn_throttle(5.0, "图像转换失败: %s" % exc)
            return

        results = self.model(frame, verbose=False, imgsz=self.imgsz,
                             max_det=1, conf=self.conf)

        data = [0, 0, 0, 0, 0, 0]
        if len(results) > 0 and len(results[0].boxes) > 0:
            x1, y1, x2, y2 = map(int, results[0].boxes[0].xyxy[0])
            x1, y1, x2, y2 = self.tracker.update(x1, y1, x2, y2)
            u = (x1 + x2) // 2
            v = (y1 + y2) // 2
            data = [u, v, x1, y1, x2, y2]
        else:
            self.tracker.reset()                       # 丢失目标后重新起卡尔曼

        self.pub.publish(Int32MultiArray(data=data))


def main():
    rospy.init_node("yolo_box_tracker")
    YoloBoxTrackerNode()
    rospy.spin()


if __name__ == "__main__":
    main()
