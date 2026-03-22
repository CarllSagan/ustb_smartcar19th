/*
 * 19th Smart Car Competition - Smart Logistics Round 2 Decision Node
 * Environment: Ubuntu 20.04 + ROS Noetic
 * Author: 111
 */

#include <ros/ros.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <std_msgs/String.h>
#include <std_msgs/Int32.h> // 假设QR码发布的是Int或者String，这里需根据 qr_msgs 修改
#include <string>
#include <thread>

// 定义导航客户端类型
typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

// === 【请在此处修改你的地图坐标】 ===
// 格式: {x, y, yaw(弧度)}
// 1. 取货点
const double POS_PICKUP[3] = {1.0, 0.5, 0.0}; 
// 2. 两个QR码识别区 (上侧用于地址Q1，下侧用于柜号Q2)
const double POS_QR_UP[3]   = {2.0, 1.0, 1.57}; 
const double POS_QR_DOWN[3] = {2.0, 0.5, 1.57};
// 3. 快递柜坐标 (A, B, C)
const double POS_CABINET_A[3] = {3.0, 2.0, 0.0}; // 对应结果 1
const double POS_CABINET_B[3] = {3.0, 1.0, 0.0}; // 对应结果 2
const double POS_CABINET_C[3] = {3.0, 0.0, 0.0}; // 对应结果 3
// 4. 起点/终点
const double POS_START[3]     = {0.0, 0.0, 0.0};

class LogisticsRobot {
private:
    ros::NodeHandle nh_;
    MoveBaseClient ac_;
    ros::Publisher tts_pub_;
    ros::Subscriber qr_sub_;
    
    std::string current_qr_data_;
    bool qr_received_;

public:
    LogisticsRobot() : ac_("move_base", true), qr_received_(false) {
        // 初始化语音发布者 (根据 ucar_bringup 或 voice_library 修改话题名)
        tts_pub_ = nh_.advertise<std_msgs::String>("/xf_mic_tts_offline_cmd", 10);
        
        // 初始化二维码订阅 (需确认 qr_pkg 发布的话题名和消息类型)
        // 假设发布的是字符串类型的数字 "1", "2" 等
        qr_sub_ = nh_.subscribe("/qr_result_msg", 1, &LogisticsRobot::qrCallback, this);

        ROS_INFO("Waiting for move_base action server...");
        ac_.waitForServer(ros::Duration(60.0));
        ROS_INFO("Connected to move base server");
    }

    // 二维码回调函数
    void qrCallback(const std_msgs::String::ConstPtr& msg) {
        current_qr_data_ = msg->data;
        qr_received_ = true;
        ROS_INFO("QR Code Detected: %s", current_qr_data_.c_str());
    }

    // 导航通用函数
    bool moveTo(const double target_pose[3]) {
        move_base_msgs::MoveBaseGoal goal;
        goal.target_pose.header.frame_id = "map";
        goal.target_pose.header.stamp = ros::Time::now();

        goal.target_pose.pose.position.x = target_pose[0];
        goal.target_pose.pose.position.y = target_pose[1];
        
        // 将欧拉角 yaw 转换为四元数
        geometry_msgs::Quaternion q;
        // 简化转换，实际建议使用 tf::createQuaternionMsgFromYaw
        // 这里手动计算 z, w (假设 x,y 轴无旋转)
        goal.target_pose.pose.orientation.z = sin(target_pose[2] / 2.0);
        goal.target_pose.pose.orientation.w = cos(target_pose[2] / 2.0);

        ROS_INFO("Sending goal: x=%.2f, y=%.2f", target_pose[0], target_pose[1]);
        ac_.sendGoal(goal);

        ac_.waitForResult();

        if(ac_.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
            ROS_INFO("Hooray, reached destination!");
            return true;
        } else {
            ROS_INFO("The base failed to move for some reason");
            return false;
        }
    }

    // 语音播报通用函数
    void speak(std::string text) {
        std_msgs::String msg;
        msg.data = text;
        tts_pub_.publish(msg);
        ROS_INFO("Speaking: %s", text.c_str());
        // 规则要求：需语音播报完毕后小车才能移动 [cite: 40]
        // 简单延时，根据语音长度调整
        ros::Duration(4.0).sleep(); 
    }

    // 等待并读取二维码
    int waitAndGetQR() {
        qr_received_ = false;
        current_qr_data_ = "";
        ros::Time start_time = ros::Time::now();
        
        // 等待直到收到二维码或超时(5秒)
        while(ros::ok() && !qr_received_) {
            if((ros::Time::now() - start_time).toSec() > 5.0) {
                ROS_WARN("QR Scan Timeout, assuming 1 for safety");
                return 1; // 默认值防止卡死
            }
            ros::spinOnce();
            ros::Duration(0.1).sleep();
        }
        
        try {
            return std::stoi(current_qr_data_);
        } catch (...) {
            return 1; 
        }
    }

    void startMission() {
        // === 子任务 1: 启动 ===
        // 规则：定时器或指令启动 [cite: 25]
        ROS_INFO("Mission Start!");

        // === 子任务 2: 取货点 & 识别 ===
        // 规则[cite: 26]: 移动至取货点，识别货物，PC端播报
        if(!moveTo(POS_PICKUP)) return;
        
        int goods_qr = waitAndGetQR();
        std::string goods_name;
        // 映射关系[cite: 32]: 1-学习用品, 2-娱乐用品, 3-生活用品
        switch(goods_qr) {
            case 1: goods_name = "学习用品"; break;
            case 2: goods_name = "娱乐用品"; break;
            case 3: goods_name = "生活用品"; break;
            default: goods_name = "未知物品"; break;
        }
        speak("我已取到" + goods_name);

        // === 子任务 3: 获取地址信息 ===
        // 规则[cite: 27]: 先去上方QR区获取信息，再去下方QR区
        
        // 1. 上方区域 Q1
        if(!moveTo(POS_QR_UP)) return;
        ros::Duration(0.5).sleep(); // 停稳识别
        int q1 = waitAndGetQR();
        ROS_INFO("Q1 detected: %d", q1);

        // 2. 下方区域 Q2
        if(!moveTo(POS_QR_DOWN)) return;
        ros::Duration(0.5).sleep(); // 停稳识别
        int q2 = waitAndGetQR();
        ROS_INFO("Q2 detected: %d", q2);

        // === 计算逻辑 ===
        // 规则[cite: 36]: number = ((Q1 + Q2) % 3 + 1)
        // 对应关系: 1->A柜, 2->B柜, 3->C柜
        int target_cabinet_num = ((q1 + q2) % 3) + 1;
        ROS_INFO("Calculated Target: %d", target_cabinet_num);

        // === 子任务 4: 前往快递站 & 停泊 ===
        // 规则[cite: 28]: 前往对应快递站停泊，播报
        const double* target_pos;
        std::string cabinet_name;

        if (target_cabinet_num == 1) {
            target_pos = POS_CABINET_A;
            cabinet_name = "A";
        } else if (target_cabinet_num == 2) {
            target_pos = POS_CABINET_B;
            cabinet_name = "B";
        } else {
            target_pos = POS_CABINET_C;
            cabinet_name = "C";
        }

        if(!moveTo(target_pos)) return;
        
        // 规则: 停泊标准为小车俯视投影在白色外边框内 
        // TEB算法通常能较好地控制最终姿态，确保 goal tolerance 设置够小
        speak("货物已送达至" + cabinet_name + "号柜，请注意查收");

        // === 子任务 5: 返回起点 ===
        // 规则[cite: 29]: 回到起点，播报求好评
        if(!moveTo(POS_START)) return;
        speak("我已完成快递运输，给个五星好评哦");

        ROS_INFO("Mission Complete!");
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "smart_logistics_commander");
    LogisticsRobot robot;
    
    // 等待启动信号 (此处简单延时模拟，比赛时建议配合 joy 此时或 ucar_accumtimer)
    ROS_INFO("Waiting 2s before start...");
    ros::Duration(2.0).sleep();

    robot.startMission();
    
    return 0;
}
