#!/usr/bin/env python
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from cv2 import aruco
from qr_msgs.srv import qr
import webbrowser
from pyzbar.pyzbar import decode

class QRController:
    def __init__(self):
        # TODO: 初始化cv_bridge用于图像格式转换
        self.bridge = CvBridge()
        # TODO: 订阅相机话题"/cam"，回调函数为img_callback
        self.image_sub = rospy.Subscriber("/cam", Image, self.img_callback)
        # TODO: 创建服务"/qr/scan_qr"，服务类型为qr，回调函数为serve
        self.qr_service = rospy.Service("/qr/scan_qr", qr, self.serve)
        # TODO: 初始化变量ids为0，barcode_data为"None"
        self.ids = []
        self.barcode_data = "None"
        self.img = None
        pass
        

    def img_callback(self, img_msg):
        # TODO: 将ROS图像消息转换为OpenCV格式(bgr8)，存储到self.img中
        self.img = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
        pass

    # def serve(self, req):
    #     # TODO: 检查请求中的start_calling标志位
    #     if req.start_calling:
    #         # TODO: 使用pyzbar库的decode函数解码self.img中的二维码
    #         if self.img is not None:
    #             decoded_objects = decode(self.img)
    #         # TODO: 遍历解码结果，提取二维码内容并转换为UTF-8字符串
    #         for obj in decoded_objects:
    #             self.barcode_data = obj.data.decode("utf-8")
                
    #         # TODO: 使用rospy.loginfo打印二维码内容
    #         rospy.loginfo(f"Detected QR Code: {self.barcode_data}")
    #         # TODO: 初始化self.ids为空列表
    #         self.ids = []
    #         # TODO: 根据二维码内容进行分类：
    #         # - "XXXX1" -> id = 1
    #         # - "XXXX2" -> id = 2  
    #         # - "XXXX3" -> id = 3
    #          if "XXXX1" in self.barcode_data:
    #             self.ids.append(1)
    #         elif "XXXX2" in self.barcode_data:
    #             self.ids.append(2)
    #         elif "XXXX3" in self.barcode_data:
    #             self.ids.append(3)
            
    #         # TODO: 检查self.ids是否有内容，如果有则返回成功和第一个id

    #         # TODO: 如果没有检测到有效二维码，返回失败和id为-1
            
            
    #     pass
    #####################################################
    def serve(self, req):
    # 检查请求中的start_calling标志位
    if req.start_calling:
        if self.img is not None:
            # 使用pyzbar库的decode函数解码self.img中的二维码
            decoded_objects = decode(self.img)
            
            # 遍历解码结果，提取二维码内容并转换为UTF-8字符串
            for obj in decoded_objects:
                self.barcode_data = obj.data.decode("utf-8")
                rospy.loginfo(f"Detected QR Code: {self.barcode_data}")
                
                # 根据二维码内容进行分类
                if "XXXX1" in self.barcode_data:
                    self.ids.append(1)
                elif "XXXX2" in self.barcode_data:
                    self.ids.append(2)
                elif "XXXX3" in self.barcode_data:
                    self.ids.append(3)
            
            # 检查self.ids是否有内容，如果有则返回成功和第一个id
            if self.ids:
                return qr.Response(success=True, id=self.ids[0])
            else:
                # 如果没有检测到有效二维码，返回失败和id为-1
                return qr.Response(success=False, id=-1)
        else:
            rospy.logwarn("No image received yet.")
            return qr.Response(success=False, id=-1)
    else:
        rospy.loginfo("QR scanning not requested.")
        return qr.Response(success=False, id=-1)
    #####################################################

if __name__ == '__main__':
    rospy.init_node("qr_node")
    rospy.loginfo("qr node started")
    
    node = QRController()
    rate = rospy.Rate(20)

    while not rospy.is_shutdown():
        rospy.spin()
        rate.sleep()
