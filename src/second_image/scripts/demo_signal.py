#!/usr/bin/env python

import rospy
from second_image_msgs.msg import signal  # 用于发布signal信号

def main():
    # 初始化ROS节点
    rospy.init_node('signal_publisher_node', anonymous=True)
    
    # 创建话题发布者，话题名为'/signal_topic'
    signal_pub = rospy.Publisher('/signal_topic', signal, queue_size=10)

    # 创建消息实例
    signal_msg = signal()
    
    rospy.loginfo("输入 's' 并回车，将发布 signal=1；输入 'q' 并回车退出程序")
    
    # 控制循环频率（避免CPU占用过高）
    rate = rospy.Rate(10)
    
    while not rospy.is_shutdown():
        input_char = " "
        input_char = input("输入:")
        if input_char == 's':
            # 输入为's'，将signal置1并发布,发布后将signal重置为0
            signal_msg.num = 1
            signal_pub.publish(signal_msg)
            signal_msg.num = 0

        
        elif input_char == 'q':
            # 输入为'q'，退出程序
            rospy.loginfo("收到退出指令，程序结束")
            break
        
        else:
            # 其他输入，提示无效
            rospy.logwarn(f"无效输入: '{input_char}'，请输入 's' 或 'q'")
        
        # 循环休眠，保持节点存活
        rate.sleep()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        rospy.loginfo("节点被中断")
