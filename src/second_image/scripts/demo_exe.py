#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import cv2
import datetime
from sensor_msgs.msg import Image
from second_image_msgs.msg import signal 
from detection_msgs.msg import BoundingBox, BoundingBoxes
from cv_bridge import CvBridge, CvBridgeError
from datetime import datetime

import os

class ImageSaverNode:
    def __init__(self):
        rospy.init_node('image_saver_executor', anonymous=True)
        self.bridge = CvBridge()  # ROS与OpenCV图像格式转换工具
        self.save_flag = False  # 保存图片标志位
        self.log_flag = False   # 终端打印标志位
        
        # 订阅按键信号的话题
        self.signal_sub = rospy.Subscriber('/signal_topic', signal, self.signal_callback, queue_size=10)
        
        # 订阅图像的话题
        self.image_sub = rospy.Subscriber('/yolov5/image_out', Image, self.image_callback, queue_size=10)
        
        # 订阅yolov5_ros包的识别话题
        self.detect_sub = rospy.Subscriber('/yolov5/detections', BoundingBoxes, self.detect_callback, queue_size=10)

        rospy.loginfo("图像保存执行节点已启动")
        rospy.loginfo("等待/signal_topic信号为1...")

    def signal_callback(self, msg):
        """按键信号话题的回调函数，用于在订阅话题之后进行相应处理"""
        if msg.num == 1 :
            rospy.loginfo("检测到signal=1，准备保存图像...")
            self.save_flag = True  # 保存图片标志位
            
            self.log_flag = True   # 终端打印标志位
            
                
    def image_callback(self, msg):
        """图像话题的回调函数，用于在订阅图像话题之后进行相应处理"""
        if self.save_flag == True:
            try:
                cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")  # 转换为 OpenCV 格式
                # cv2.imwrite("saved_image.jpg", cv_image)  # 保存图像

                # 获取当前时间并格式化为字符串
                current_time = datetime.now().strftime("%Y%m%d_%H%M%S")
                file_name = f"saved_image_{current_time}.jpg"
                # 保存图像
                cv2.imwrite(file_name, cv_image)

                print("当前工作目录:", os.getcwd())
                rospy.loginfo("图像已保存")
            except CvBridgeError as e:
                rospy.logerr("CvBridge Error: {0}".format(e))
            finally:
                self.save_flag = False
                
        
    # def detect_callback(self, msg):
    #     """识别话题的回调函数，用于在订阅识别话题之后进行相应处理"""
    #     if self.log_flag ==True :
    #         rospy.loginfo("收到检测结果，包含 %d 个目标", len(msg.bounding_boxes))
    #         for bbox in msg.bounding_boxes:
    #             #rospy.loginfo("目标类别: %s, 置信度: %.2f", bbox.Class, bbox.probability)
    #             #rospy.loginfo("边界框坐标: xmin=%d, ymin=%d, xmax=%d, ymax=%d", bbox.xmin, bbox.ymin, bbox.xmax, bbox.ymax)
    #             rospy.loginfo("目标类别: %s", bbox.Class)
    #         self.log_flag=False

    def detect_callback(self, msg):
        """识别话题的回调函数，用于在订阅识别话题之后进行相应处理"""
        if self.log_flag:
            rospy.loginfo("收到检测结果，包含 %d 个目标", len(msg.bounding_boxes))
            
            # 创建一个列表，用于存储每个目标类别的信息
            class_info_list = []
            
            for bbox in msg.bounding_boxes:
                # 将每个目标类别的信息添加到列表中
                class_info_list.append(bbox.Class)
            
            # 将列表中的所有信息拼接成一个字符串，用逗号分隔
            class_info_str = ", ".join(class_info_list)
            
            # 一次性输出所有目标类别的信息
            rospy.loginfo("目标类别: %s", class_info_str)
            
            self.log_flag = False

if __name__ == '__main__':
    ImageSaverNode()
    rospy.spin()
