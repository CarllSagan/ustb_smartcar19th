#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <tf/transform_listener.h>
#include <cmath>
#include <qr_msgs/qr.h>
#include <angles/angles.h> // 引入角度处理库
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <map>
#include <string>
#include <detection_msgs/BoundingBoxes.h>


using namespace std;
using MoveBaseClient = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;


// --- PID 控制器类 (保持不变) ---
class PIDController {
public:
    PIDController(double kP, double kI, double kD, double max_out, double min_out)
        : kP_(kP), kI_(kI), kD_(kD), max_out_(max_out), min_out_(min_out), 
          prev_error_(0.0), integral_(0.0) {}

    double compute(double target, double current, double dt) {
        double error = target - current; 
        
        // 积分项
        integral_ += error * dt;
        // 积分限幅
        if (integral_ > 10.0) integral_ = 10.0;
        if (integral_ < -10.0) integral_ = -10.0;

        double derivative = (error - prev_error_) / dt;
        
        double output = kP_ * error + kI_ * integral_ + kD_ * derivative;
        
        prev_error_ = error;

        // 输出限幅
        if (output > max_out_) output = max_out_;
        if (output < min_out_) output = min_out_;
        
        return output;
    }

    void reset() {
        prev_error_ = 0.0;
        integral_ = 0.0;
    }

private:
    double kP_, kI_, kD_;
    double max_out_, min_out_;
    double prev_error_, integral_;
};


// ==========================================
// 开环控制辅助函数
// ==========================================

/**
 * @brief 开环旋转函数：以固定角速度旋转指定时间。
 * @param vel_pub ROS发布者
 * @param angular_z 角速度 (rad/s)，正值向左/逆时针，负值向右/顺时针
 * @param duration_sec 旋转持续时间 (s)
 */
void rotate_open_loop(ros::Publisher& vel_pub, double angular_z, double duration_sec) {
    ros::Rate rate(50); 
    geometry_msgs::Twist cmd;
    cmd.angular.z = angular_z;

    ROS_INFO("Starting rotation at %.2f rad/s for %.2f s.", angular_z, duration_sec);
    
    ros::Time start_time = ros::Time::now();
    while (ros::ok() && (ros::Time::now() - start_time).toSec() < duration_sec) {
        vel_pub.publish(cmd);
        ros::spinOnce();
        rate.sleep();
    }
    
    // 停止
    cmd.angular.z = 0.0;
    vel_pub.publish(cmd);
    ROS_INFO("Rotation finished.");
}

/**
 * @brief 开环平移函数：以固定线速度前进/平移指定时间。
 * @param vel_pub ROS发布者
 * @param linear_x 线速度 (m/s)，用于向前/后移动
 * @param linear_y 线速度 (m/s)，用于横向左/右平移
 * @param duration_sec 移动持续时间 (s)
 */
void move_straight_open_loop(ros::Publisher& vel_pub, double linear_x, double linear_y, double duration_sec) {
    ros::Rate rate(50);
    geometry_msgs::Twist cmd;
    cmd.linear.x = linear_x;
    cmd.linear.y = linear_y; 
    cmd.angular.z = 0.0;     

    ROS_INFO("Starting linear move (x=%.2f, y=%.2f) for %.2f s.", linear_x, linear_y, duration_sec);

    ros::Time start_time = ros::Time::now();
    while (ros::ok() && (ros::Time::now() - start_time).toSec() < duration_sec) {
        vel_pub.publish(cmd);
        ros::spinOnce();
        rate.sleep();
    }
    
    // 停止
    cmd.linear.x = 0.0;
    cmd.linear.y = 0.0; 
    vel_pub.publish(cmd);
    ROS_INFO("Linear move finished.");
}


//================================
//回调函数
//=================================

// 全局变量，用于存储检测结果
std::vector<detection_msgs::BoundingBox> detected_objects;

// 回调函数，用于接收检测结果
void detectionCallback(const detection_msgs::BoundingBoxes::ConstPtr& msg)
{
    detected_objects = msg->bounding_boxes;

    // 打印检测结果（调试用）
    for (const auto& box : detected_objects)
    {
        ROS_INFO("检测到物体: %s, 置信度: %.2f", box.Class.c_str(), box.probability);
    }
}

// --- 购物任务语音播报辅助函数 ---
void play_shopping_voice(const std::vector<std::string>& shopping_list) {
    // 语音库基础路径
    string base_path = "/home/sagan/ustb_19th_smartcar/src/voice_library/";
    
    // 物品名称中英文映射
    auto toChinese = [](const std::string &s){
        if (s == "fruit") return std::string("水果");
        if (s == "vegetable") return std::string("蔬菜");
        if (s == "dessert") return std::string("甜点");
        return s;
    };

    // 检查购物列表是否为空
    if (shopping_list.empty()) {
        ROS_WARN("购物列表为空，不进行语音播报");
        return;
    }

    ROS_INFO("开始语音播报购物任务...");

    // 1. 播放开头固定部分
    string start_command = "aplay " + base_path + "本次需要采购的物品为.wav";
    int ret = system(start_command.c_str());
    if (ret != 0) {
        ROS_WARN("Failed to play start audio.");
    }
    ros::Duration(0.5).sleep(); // 等待语音播放完成

    // 2. 逐个播放物品名称
    for (size_t i = 0; i < shopping_list.size(); i++) {
        string item_chinese = toChinese(shopping_list[i]);
        string item_command;
        
        // 根据物品类型选择对应的语音文件
        if (shopping_list[i] == "fruit") {
            item_command = "aplay " + base_path + "水果.wav";
        } else if (shopping_list[i] == "vegetable") {
            item_command = "aplay " + base_path + "蔬菜.wav";
        } else if (shopping_list[i] == "dessert") {
            item_command = "aplay " + base_path + "甜品.wav";
        } else {
            ROS_WARN("未知物品类型: %s", shopping_list[i].c_str());
            continue;
        }
        
        ROS_INFO("play item: %s", item_chinese.c_str());
        ret = system(item_command.c_str());
        if (ret != 0) {
            ROS_WARN("Failed to play item audio: %s", shopping_list[i].c_str());
        }
        
        // 3. 处理连接词（"和"）
        if (i == shopping_list.size() - 2) { // 倒数第二个物品
            string and_command = "aplay " + base_path + "和.wav";
            ret = system(and_command.c_str());
            if (ret != 0) {
                ROS_WARN("Failed to play 'and' audio.");
            }
            ros::Duration(0.3).sleep();
        } else if (i < shopping_list.size() - 1) {
            // 如果不是最后一个物品，添加短暂停顿
            ros::Duration(0.2).sleep();
        }
    }

    ROS_INFO("task voice broadcast finished");
}

// --- 物品抓取语音播报辅助函数 ---
void play_pickup_voice(const std::string& object_name) {
    // 语音库基础路径
    string base_path = "/home/sagan/ustb_19th_smartcar/src/voice_library/";
    
    ROS_INFO("开始物品抓取语音播报，原始物品名称: %s", object_name.c_str());

    // 1. 播放开头固定部分 "我已取到"
    string start_command = "aplay " + base_path + "我已取到.wav";
    ROS_INFO("播放开头: %s", start_command.c_str());
    int ret = system(start_command.c_str());
    if (ret != 0) {
        ROS_WARN("Failed to play start audio.");
    }
    ros::Duration(0.8).sleep(); // 等待语音播放完成

    // 2. 播放物品名称 - 使用更智能的匹配逻辑
    string item_command;
    string cleaned_name = object_name;
    
    // 清理字符串中的特殊字符和问号
    cleaned_name.erase(std::remove(cleaned_name.begin(), cleaned_name.end(), '?'), cleaned_name.end());
    
    // 转换为小写以便匹配
    std::transform(cleaned_name.begin(), cleaned_name.end(), cleaned_name.begin(), ::tolower);
    
    ROS_INFO("清理后的物品名称: %s", cleaned_name.c_str());
    
    // 使用包含匹配而非精确匹配
    if (cleaned_name.find("apple") != std::string::npos || cleaned_name.find("苹果") != std::string::npos) {
        item_command = "aplay " + base_path + "苹果.wav";
        ROS_INFO("匹配到: 苹果");
    } else if (cleaned_name.find("banana") != std::string::npos || cleaned_name.find("香蕉") != std::string::npos) {
        item_command = "aplay " + base_path + "banana.wav";
        ROS_INFO("匹配到: 香蕉");
    } else if (cleaned_name.find("watermelon") != std::string::npos || cleaned_name.find("西瓜") != std::string::npos) {
        item_command = "aplay " + base_path + "西瓜.wav";
        ROS_INFO("匹配到: 西瓜");
    } else if (cleaned_name.find("tomato") != std::string::npos || cleaned_name.find("番茄") != std::string::npos) {
        item_command = "aplay " + base_path + "番茄.wav";
        ROS_INFO("匹配到: 番茄");
    } else if (cleaned_name.find("potato") != std::string::npos || cleaned_name.find("土豆") != std::string::npos) {
        item_command = "aplay " + base_path + "土豆.wav";
        ROS_INFO("匹配到: 土豆");
    } else if (cleaned_name.find("chili") != std::string::npos || cleaned_name.find("辣椒") != std::string::npos) {
        item_command = "aplay " + base_path + "辣椒.wav";
        ROS_INFO("匹配到: 辣椒");
    } else if (cleaned_name.find("cake") != std::string::npos || cleaned_name.find("蛋糕") != std::string::npos) {
        item_command = "aplay " + base_path + "蛋糕.wav";
        ROS_INFO("匹配到: 蛋糕");
    } else if (cleaned_name.find("cola") != std::string::npos || cleaned_name.find("coke") != std::string::npos || cleaned_name.find("可乐") != std::string::npos) {
        item_command = "aplay " + base_path + "可乐.wav";
        ROS_INFO("匹配到: 可乐");
    } else if (cleaned_name.find("milk") != std::string::npos || cleaned_name.find("牛奶") != std::string::npos) {
        item_command = "aplay " + base_path + "牛奶.wav";
        ROS_INFO("匹配到: 牛奶");
    } else {
        ROS_WARN("未知物品类型: %s (清理后: %s)", object_name.c_str(), cleaned_name.c_str());
        
        // 尝试直接使用原始名称（去掉问号后）
        if (!cleaned_name.empty()) {
            ROS_WARN("尝试使用清理后的名称: %s", cleaned_name.c_str());
        }
        return;
    }
    
    ROS_INFO("播放物品语音文件: %s", item_command.c_str());
    ret = system(item_command.c_str());
    if (ret != 0) {
        ROS_WARN("播放物品音频失败: %s", cleaned_name.c_str());
        ROS_WARN("命令: %s", item_command.c_str());
    } else {
        ROS_INFO("成功播放物品: %s", cleaned_name.c_str());
    }
    
    ros::Duration(0.8).sleep(); // 等待物品名称播放完成

    ROS_INFO("物品抓取语音播报完成");
}

// --- 采购任务完成语音播报辅助函数 ---
void play_shopping_complete_voice(const std::vector<std::string>& detected_items) {
    // 语音库基础路径
    string base_path = "/home/sagan/ustb_19th_smartcar/src/voice_library/";
    
    // 检查检测到的物品列表是否为空
    if (detected_items.empty()) {
        ROS_WARN("检测到的物品列表为空，不进行语音播报");
        return;
    }

    ROS_INFO("开始采购任务完成语音播报...");
    ROS_INFO("检测到的物品数量: %ld", detected_items.size());

    // 1. 播放开头固定部分 "我已完成采购任务，本次采购物品为"
    string start_command = "aplay " + base_path + "我已完成采购任务，本次采购物品为.wav";
    ROS_INFO("播放开头: %s", start_command.c_str());
    int ret = system(start_command.c_str());
    if (ret != 0) {
        ROS_WARN("Failed to play start audio.");
    }
    ros::Duration(1.5).sleep(); // 等待语音播放完成

    // 2. 逐个播放物品名称
    for (size_t i = 0; i < detected_items.size(); i++) {
        string item_command;
        string item_name = detected_items[i];
        
        // 更彻底的字符串清理
        // 移除所有非字母字符（保留字母用于匹配英文名称）
        item_name.erase(std::remove_if(item_name.begin(), item_name.end(), 
            [](char c) { return !std::isalpha(c) && !std::isspace(c); }), 
            item_name.end());
        
        // 转换为小写以便匹配
        std::transform(item_name.begin(), item_name.end(), item_name.begin(), ::tolower);
        
        // 去除首尾空格
        item_name.erase(0, item_name.find_first_not_of(" \t\n\r\f\v"));
        item_name.erase(item_name.find_last_not_of(" \t\n\r\f\v") + 1);
        
        ROS_INFO("处理物品: 原始='%s', 清理后='%s'", detected_items[i].c_str(), item_name.c_str());
        
        // 打印每个字符的ASCII码，用于调试
        ROS_INFO("清理后字符串的ASCII码:");
        for (char c : item_name) {
            ROS_INFO("  字符 '%c' = %d", c, static_cast<int>(c));
        }
        
        // 根据物品类型选择对应的语音文件 - 支持多种可能的名称变体
        if (item_name == "苹果" || item_name.find("apple") != std::string::npos) {
            item_command = "aplay " + base_path + "苹果.wav";
            ROS_INFO("匹配到: 苹果");
        } else if (item_name == "香蕉" || item_name == "banana") {
            item_command = "aplay " + base_path + "香蕉.wav";
            ROS_INFO("匹配到: 香蕉");
        } else if (item_name == "西瓜" || item_name.find("watermelon") != std::string::npos) {
            item_command = "aplay " + base_path + "西瓜.wav";
            ROS_INFO("匹配到: 西瓜");
        } else if (item_name == "番茄" || item_name.find("tomato") != std::string::npos) {
            item_command = "aplay " + base_path + "番茄.wav";
            ROS_INFO("匹配到: 番茄");
        } else if (item_name == "土豆" || item_name.find("potato") != std::string::npos) {
            item_command = "aplay " + base_path + "土豆.wav";
            ROS_INFO("匹配到: 土豆");
        } else if (item_name == "辣椒" || item_name.find("pepper") != std::string::npos) {
            item_command = "aplay " + base_path + "辣椒.wav";
            ROS_INFO("匹配到: 辣椒");
        } else if (item_name == "蛋糕" || item_name.find("cake") != std::string::npos) {
            item_command = "aplay " + base_path + "蛋糕.wav";
            ROS_INFO("匹配到: 蛋糕");
        } else if (item_name == "可乐" || item_name.find("cola") != std::string::npos || item_name.find("coke") != std::string::npos) {
            item_command = "aplay " + base_path + "可乐.wav";
            ROS_INFO("匹配到: 可乐");
        } else if (item_name == "牛奶" || item_name.find("milk") != std::string::npos) {
            item_command = "aplay " + base_path + "牛奶.wav";
            ROS_INFO("匹配到: 牛奶");
        } else {
            ROS_WARN("未知物品类型: 原始='%s', 清理后='%s'", detected_items[i].c_str(), item_name.c_str());
            
            // 尝试使用更宽松的匹配
            if (item_name.find("bana") != std::string::npos) {
                item_command = "aplay " + base_path + "香蕉.wav";
                ROS_INFO("通过宽松匹配找到: 香蕉");
            } else {
                continue;
            }
        }
        
        ROS_INFO("播放物品语音: %s", item_command.c_str());
        ret = system(item_command.c_str());
        if (ret != 0) {
            ROS_WARN("播放物品音频失败: %s", item_name.c_str());
        } else {
            ROS_INFO("成功播放物品: %s", item_name.c_str());
        }
        
        // 3. 处理连接词（"和"）
        if (i == detected_items.size() - 2) { // 倒数第二个物品
            ROS_INFO("播放连接词'和'");
            string and_command = "aplay " + base_path + "和.wav";
            ret = system(and_command.c_str());
            if (ret != 0) {
                ROS_WARN("Failed to play 'and' audio.");
            }
            ros::Duration(0.5).sleep();
        } else if (i < detected_items.size() - 1) {
            // 如果不是最后一个物品，添加短暂停顿
            ROS_INFO("添加物品间停顿");
            ros::Duration(0.3).sleep();
        } else {
            ROS_INFO("最后一个物品，无需连接词");
        }
        
        ROS_INFO("完成第 %ld 个物品的播报", i+1);
    }

    ROS_INFO("采购任务完成语音播报完成");
}

// ==========================================
// 主函数
// ==========================================

int main(int argc, char** argv)
{

    ros::init(argc, argv, "move_x_pid_final");
    ros::NodeHandle nh;

    std::map<std::string, int> shelf_map_results;

    ros::ServiceClient qr_client = nh.serviceClient<qr_msgs::qr>("/qr/scan_qr");
    ros::Publisher vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    tf::TransformListener listener;

    // 订阅检测结果
    ros::Subscriber sub = nh.subscribe("/yolov5/detections", 10, detectionCallback);
    ROS_INFO("subscribed /yolov5/detections topic");
    

    ros::Rate rate(10);
    const double dt = 0.05;

    // ------------------------------------------------------------------
    // 变量初始化 (统一在函数顶部声明，解决 redeclaration 错误)
    // ------------------------------------------------------------------
    double target_x = -2.78;    // Phase 1 目标 X
    double target_y = 0.0;      // Phase 1 目标 Y
    double goal_tolerance = 0.08; 
    
    double angular_speed = 0.0;
    const double TARGET_ANGLE_90 = M_PI / 2.0; // 90度常量
    double rotation_duration = 0.0;
    
    double linear_speed = 0.4; // 通用线性速度
    double distance_to_move = 0.0;
    double move_duration = 0.0;
    
    tf::StampedTransform transform; // TF 变量只声明一次
    geometry_msgs::Twist stop_cmd; // 停止指令 (0, 0, 0)
    
    PIDController pid_x(1.5, 0.4, 0.1, 0.6, -0.6); 
    PIDController pid_y(1.5, 0.0, 0.0, 0.3, -0.3);

    std::vector<std::string> all_detected_items;
// ------------------------------------------------------------------
    // === Phase 1: PID Move to X=-2.68 ===
    // ------------------------------------------------------------------
     

    // 等待 TF 树建立 (代码省略)

    bool target_reached = false;
    while (ros::ok() && !target_reached)
    {
        // ... (Phase 1 闭环控制循环，使用已声明的 transform)
        try {
            listener.lookupTransform("map", "base_link", ros::Time(0), transform);
        }
        catch (tf::TransformException &ex) {
            ROS_WARN_THROTTLE(1.0, "TF Error: %s", ex.what());
            ros::Duration(0.1).sleep();
            continue;
        }

        double current_x = transform.getOrigin().x();
        double current_y = transform.getOrigin().y();
        double dist_error = std::abs(target_x - current_x);

        if (dist_error < goal_tolerance) {
            ROS_INFO("Phase 1 Target Reached! Stopping.");
            target_reached = true;
            break;
        }

        double vel_x = pid_x.compute(target_x, current_x, dt);
        double vel_y = pid_y.compute(target_y, current_y, dt); 

        geometry_msgs::Twist cmd;
        cmd.linear.x = vel_x; 
        cmd.linear.y = vel_y; 
        vel_pub.publish(cmd);

        ros::spinOnce();
        rate.sleep();
    }
    
    vel_pub.publish(stop_cmd);
    ros::Duration(0.5).sleep(); 
    

    // ------------------------------------------------------------------
    // === Phase 2: Rotate 180 degrees Left (Towards Map Y+) ===
    // ------------------------------------------------------------------
    
    ROS_INFO("=== Phase 2: Rotate 90 degrees Left ===");
    
    angular_speed = 0.45; // 正值向左
    rotation_duration = TARGET_ANGLE_90*2 / angular_speed; 
    
    rotate_open_loop(vel_pub, angular_speed, rotation_duration);
    ros::Duration(1.0).sleep();

//     // ------------------------------------------------------------------
// // === Phase 4 (Scan): 调用 QR 服务进行【货架信息】扫描 ===
// // ------------------------------------------------------------------

// ROS_INFO("=== Phase 4 (Scan): 调用 /qr/scan_qr 服务进行二维码扫描（货架信息）===");

// // 声明并初始化服务消息 (使用用户指定的 qr_srv 变量名)
// qr_msgs::qr qr_srv;
// qr_srv.request.start_calling = true;

// // 1. 调用服务
// if (!qr_client.call(qr_srv))
// {
//     ROS_ERROR("货架信息二维码服务调用失败！请检查 qr_node 是否运行。");
//     // 如果是关键信息，可以考虑在此处 return 0;
// }
// else if (!qr_srv.response.success)
// {
//     ROS_ERROR("货架信息二维码识别失败！请检查机器人姿态或二维码清晰度。");
//     // 如果是关键信息，可以考虑在此处 return 0;
// }
// else // 识别成功
// {
//     // ============================================================
//     // 解析返回的 id 数组 (货架信息)
//     // 假设返回格式：res.id[0]=水果货架号, res.id[1]=蔬菜货架号, res.id[2]=甜点货架号
//     // ============================================================

//     if (qr_srv.response.id.size() >= 3)
//     {
//         // 将结果存储到全局/局部 map 中，供后续购物循环使用
//         shelf_map_results.clear(); 
        
//         shelf_map_results["fruit"]     = qr_srv.response.id[0];
//         shelf_map_results["vegetable"] = qr_srv.response.id[1];
//         shelf_map_results["dessert"]   = qr_srv.response.id[2];
        
//         // 2. 打印解析结果
//         ROS_INFO("✅ 货架信息识别成功！");
//         ROS_INFO(" 水果 (fruit) 位于货架 ID: %d", shelf_map_results["fruit"]);
//         ROS_INFO(" 蔬菜 (vegetable) 位于货架 ID: %d", shelf_map_results["vegetable"]);
//         ROS_INFO(" 甜点 (dessert) 位于货架 ID: %d", shelf_map_results["dessert"]);

//         // ------------------------------------------------------------
//         // 生成中文输出（终端打印）
//         // ------------------------------------------------------------
//         auto toChinese = [](const std::string &s){
//             if (s == "fruit") return std::string("水果");
//             if (s == "vegetable") return std::string("蔬菜");
//             if (s == "dessert") return std::string("甜点");
//             return s;
//         };
        
//         ROS_WARN_STREAM("\n============================================\n"
//                         << "货架分配结果:\n"
//                         << " 水果 (" << toChinese("fruit") << ") -> 货架 ID: " << shelf_map_results["fruit"] << "\n"
//                         << " 蔬菜 (" << toChinese("vegetable") << ") -> 货架 ID: " << shelf_map_results["vegetable"] << "\n"
//                         << " 甜点 (" << toChinese("dessert") << ") -> 货架 ID: " << shelf_map_results["dessert"] << "\n"
//                         << "============================================\n");
//     }
//     else
//     {
//         ROS_ERROR("货架信息二维码返回的 ID 数组大小不足 (预期 >= 3)。实际大小: %ld", qr_srv.response.id.size());
//     }
// }

// ros::Duration(0.5).sleep();

        // ============================================================
    // === Phase 2 完成：扫描第一个二维码（购物任务） ===
    // ============================================================

    ROS_INFO("调用 /qr/scan_qr 服务进行二维码扫描（购物任务）");

    qr_msgs::qr qr_srv;
    qr_srv.request.start_calling = true;

    if (!qr_client.call(qr_srv))
    {
        ROS_ERROR("二维码服务调用失败！");
        return 0;
    }

    if (!qr_srv.response.success)
    {
        ROS_ERROR("二维码识别失败！");
        return 0;
    }

    // ============================================================
    // 解析返回的 id 数组
    // ============================================================

    std::vector<std::string> shopping_list;   // 存储英文名
    for (int id : qr_srv.response.id)
    {
        if (id == 1) shopping_list.push_back("fruit");
        if (id == 2) shopping_list.push_back("vegetable");
        if (id == 3) shopping_list.push_back("dessert");
    }

    ROS_INFO("购物任务识别成功，物品数量: %ld", shopping_list.size());
    for (auto &x : shopping_list)
        ROS_INFO("任务物品: %s", x.c_str());


    // ============================================================
    // 生成中文输出（终端打印）
    // ============================================================

    auto toChinese = [](const std::string &s){
        if (s == "fruit") return std::string("水果");
        if (s == "vegetable") return std::string("蔬菜");
        if (s == "dessert") return std::string("甜点");
        return s;
    };

    std::string speech = "本次需要采购的物品为";

    for (size_t i = 0; i < shopping_list.size(); i++)
    {
        speech += toChinese(shopping_list[i]);
        if (i == 0 && shopping_list.size() == 2)
            speech += "和";
    }

    // ====== 只在终端打印，不语音播报 ======
    ROS_WARN_STREAM("\n===========================\n"
                    << speech <<
                    "\n===========================");

    ros::Duration(0.5).sleep();


    // ------------------------------------------------------------------
    // === Phase 3: Move Forward to x = -3.30, then Rotate Right 90° ===
    // ------------------------------------------------------------------
    ROS_INFO("=== Phase 3: Move to x = -3.30, then turn right 90 deg ===");

    double target_x_phase3 = -3.30;
    double tolerance_phase3 = 0.06;

    bool p3_reached = false;
    while (ros::ok() && !p3_reached)
    {
        try {
            listener.lookupTransform("map", "base_link", ros::Time(0), transform);
        }
        catch (tf::TransformException &ex) {
            ROS_WARN_THROTTLE(1.0, "TF Error: %s", ex.what());
            ros::Duration(0.1).sleep();
            continue;
        }

        double current_x = transform.getOrigin().x();
        double error = target_x_phase3 - current_x;

        if (fabs(error) < tolerance_phase3) {
            ROS_INFO("Reached x = -3.30");
            p3_reached = true;
            break;
        }

        geometry_msgs::Twist cmd;
        cmd.linear.x = 0.25 * (error > 0 ? -1 : 1);  // 朝 x 正方向运动
        cmd.angular.z = 0.0;
        vel_pub.publish(cmd);

        ros::spinOnce();
        rate.sleep();
    }

    // 停车
    vel_pub.publish(stop_cmd);
    ros::Duration(0.5).sleep();


    // ---- Phase 3 Part 2: Rotate Right 90 degrees ----
    ROS_INFO("Phase 3: Rotate right 90 degrees");

    double angular_speed_right = -0.5;  // 右转 -> 负角速度
    double rotate_duration_right = TARGET_ANGLE_90 / fabs(angular_speed_right);

    rotate_open_loop(vel_pub, angular_speed_right, rotate_duration_right);
    ros::Duration(1.0).sleep();

    ROS_INFO("=== Phase 3 Completed ===");

    // ============================================================
    // === 在 Phase 3 结束后进行语音播报 ===
    // ============================================================

    ROS_INFO("=== 开始语音播报购物任务，小车原地等待 ===");

    // 确保小车完全停止
    vel_pub.publish(stop_cmd);
    ros::Duration(0.5).sleep();

    // 调用语音播报函数
    play_shopping_voice(shopping_list);

    ROS_INFO("=== 语音播报完成，继续执行 Phase 4 ===");

    // ------------------------------------------------------------------
// === Phase 4: Use TEB + move_base to navigate to target point (-3.18, 2.36) and scan shelf information ===
// ------------------------------------------------------------------

// 🎯 Ensure these variables are declared at the top of main function:
// MoveBaseClient ac("move_base", true);
// ros::ServiceClient qr_client = nh.serviceClient<qr_msgs::qr>("/qr/scan_qr"); 
// std::map<std::string, int> shelf_map_results; 
// ------------------------------------------------------------------
// === Phase 4: 使用 TEB + move_base 导航到目标点 (-3.18, 2.36)，同时进行二维码扫描 ===
// 如果导航途中识别成功，则取消导航并进入下一阶段
// ------------------------------------------------------------------

// 🎯 前提条件：ac, qr_client, qr_srv, shelf_map_results 变量已在 main 函数顶部声明。

ROS_INFO("=== Phase 4: 发送导航目标，机器人将移动到目标点 (-3.18, 2.0)，同时进行二维码扫描 ===");

// 初始化导航客户端
MoveBaseClient ac("move_base", true);
ROS_INFO("等待 move_base 服务器...");
ac.waitForServer();
ROS_INFO("move_base 已连接！开始导航");

double goal_x = -3.18;
double goal_y = 1.90;
// 保持车头朝向地图上方 (正 Y 轴)
double goal_yaw = M_PI / 2.0; 

// 1. 设置并发送导航目标
move_base_msgs::MoveBaseGoal goal;
goal.target_pose.header.frame_id = "map";
goal.target_pose.header.stamp = ros::Time::now();
goal.target_pose.pose.position.x = goal_x;
goal.target_pose.pose.position.y = goal_y;
tf::Quaternion q = tf::createQuaternionFromYaw(goal_yaw); 
goal.target_pose.pose.orientation.x = q.x();
goal.target_pose.pose.orientation.y = q.y();
goal.target_pose.pose.orientation.z = q.z();
goal.target_pose.pose.orientation.w = q.w();

ac.sendGoal(goal);
ROS_INFO("已发送导航目标 (X=%.2f, Y=%.2f, Yaw=%.2f)。等待导航完成...", goal_x, goal_y, goal_yaw);

// 启动二维码识别服务
bool qr_success = false;
// ros::Rate rate(10); // 10 Hz 检查频率

// 2. 在导航过程中尝试二维码识别
while (ros::ok() && !qr_success)
{
    // 调用 QR 服务进行【货架信息】扫描
    qr_srv.request.start_calling = true;

    if (!qr_client.call(qr_srv))
    {
        ROS_ERROR("货架信息二维码服务调用失败！请检查 qr_node 是否运行。");
    }
    else if (qr_srv.response.success)
    {
        // 解析返回的 id 数组 (货架信息)
        if (qr_srv.response.id.size() >= 3)
        {
            shelf_map_results.clear(); 
            
            shelf_map_results["fruit"]     = qr_srv.response.id[0];
            shelf_map_results["vegetable"] = qr_srv.response.id[1];
            shelf_map_results["dessert"]   = qr_srv.response.id[2];
            
            // 打印解析结果
            ROS_INFO("货架信息识别成功！");
            ROS_INFO(" 水果 (fruit) 位于货架 ID: %d", shelf_map_results["fruit"]);
            ROS_INFO(" 蔬菜 (vegetable) 位于货架 ID: %d", shelf_map_results["vegetable"]);
            ROS_INFO(" 甜点 (dessert) 位于货架 ID: %d", shelf_map_results["dessert"]);

            // 生成中文输出（终端打印）
            auto toChinese = [](const std::string &s){
                if (s == "fruit") return std::string("水果");
                if (s == "vegetable") return std::string("蔬菜");
                if (s == "dessert") return std::string("甜点");
                return s;
            };
            
            ROS_WARN_STREAM("\n============================================\n"
                            << "货架分配结果:\n"
                            << " 水果 (" << toChinese("fruit") << ") -> 货架 ID: " << shelf_map_results["fruit"] << "\n"
                            << " 蔬菜 (" << toChinese("vegetable") << ") -> 货架 ID: " << shelf_map_results["vegetable"] << "\n"
                            << " 甜点 (" << toChinese("dessert") << ") -> 货架 ID: " << shelf_map_results["dessert"] << "\n"
                            << "============================================\n");

            // 识别成功，取消导航任务
            qr_success = true;
            ac.cancelGoal();
            ROS_INFO("二维码识别成功，取消导航任务，进入下一阶段");
            break;
        }
        else
        {
            ROS_ERROR("货架信息二维码返回的 ID 数组大小不足 (预期 >= 3)。实际大小: %ld", qr_srv.response.id.size());
        }
    }

    // 检查导航是否完成
    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        ROS_INFO("导航成功完成，但二维码识别未成功。继续后续逻辑...");
        break;
    }

    rate.sleep();
}

if (!qr_success)
{
    ROS_WARN("导航完成但二维码识别未成功，继续后续逻辑...");
}

ros::Duration(1.0).sleep();

// // ------------------------------------------------------------------
// // === Phase 4: 使用 TEB + move_base 导航到目标点 (-3.18, 2.36)，到达后再扫描货架信息 ===
// // ------------------------------------------------------------------

// // 🎯 前提条件：ac, qr_client, qr_srv, shelf_map_results 变量已在 main 函数顶部声明。

// ROS_INFO("=== Phase 4: 发送导航目标，机器人将首先移动到目标点 (-3.18, 2.0) ===");

// MoveBaseClient ac("move_base", true);
// ROS_INFO("等待 move_base 服务器...");
// ac.waitForServer();
// ROS_INFO("move_base 已连接！开始导航");

// double goal_x = -3.18;
// double goal_y = 1.90;
// // 保持车头朝向地图上方 (正 Y 轴)
// double goal_yaw = M_PI / 2.0; 

// // 1. 设置并发送导航目标
// move_base_msgs::MoveBaseGoal goal;
// goal.target_pose.header.frame_id = "map";
// goal.target_pose.header.stamp = ros::Time::now();
// goal.target_pose.pose.position.x = goal_x;
// goal.target_pose.pose.position.y = goal_y;
// tf::Quaternion q = tf::createQuaternionFromYaw(goal_yaw); 
// goal.target_pose.pose.orientation.x = q.x();
// goal.target_pose.pose.orientation.y = q.y();
// goal.target_pose.pose.orientation.z = q.z();
// goal.target_pose.pose.orientation.w = q.w();

// ac.sendGoal(goal);
// ROS_INFO("已发送导航目标 (X=%.2f, Y=%.2f, Yaw=%.2f)。等待导航完成...", goal_x, goal_y, goal_yaw);

// // 2. 等待导航完成 (阻塞)
// bool finished_before_timeout = ac.waitForResult(ros::Duration(60.0)); 

// // 3. 检查导航结果，成功后进行二维码扫描
// if (finished_before_timeout &&
//     ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
// {
//     ROS_INFO(" TEB 导航成功到达 Phase 4 最终目标点！机器人已停止，开始扫描...");

//     // ------------------------------------------------------------------
//     // 3.1. 调用 QR 服务进行【货架信息】扫描 (同步阻塞)
//     // ------------------------------------------------------------------

//     ROS_INFO("=== Phase 4 (Scan): 调用 /qr/scan_qr 服务进行二维码扫描（货架信息）===");

//     // 直接使用已声明的 qr_srv 变量
//     qr_srv.request.start_calling = true;

//     // 调用服务
//     if (!qr_client.call(qr_srv))
//     {
//         ROS_ERROR("货架信息二维码服务调用失败！请检查 qr_node 是否运行。");
//     }
//     else if (!qr_srv.response.success)
//     {
//         ROS_ERROR("货架信息二维码识别失败！请检查机器人姿态或二维码清晰度。");
//     }
//     else // 识别成功
//     {
//         // ============================================================
//         // 解析返回的 id 数组 (货架信息)
//         // ============================================================

//         if (qr_srv.response.id.size() >= 3)
//         {
//             // 将结果存储到全局/局部 map 中，供后续购物循环使用
//             shelf_map_results.clear(); 
            
//             shelf_map_results["fruit"]     = qr_srv.response.id[0];
//             shelf_map_results["vegetable"] = qr_srv.response.id[1];
//             shelf_map_results["dessert"]   = qr_srv.response.id[2];
            
//             // 打印解析结果
//             ROS_INFO("货架信息识别成功！");
//             ROS_INFO(" 水果 (fruit) 位于货架 ID: %d", shelf_map_results["fruit"]);
//             ROS_INFO(" 蔬菜 (vegetable) 位于货架 ID: %d", shelf_map_results["vegetable"]);
//             ROS_INFO(" 甜点 (dessert) 位于货架 ID: %d", shelf_map_results["dessert"]);

//             // 生成中文输出（终端打印）
//             auto toChinese = [](const std::string &s){
//                 if (s == "fruit") return std::string("水果");
//                 if (s == "vegetable") return std::string("蔬菜");
//                 if (s == "dessert") return std::string("甜点");
//                 return s;
//             };
            
//             ROS_WARN_STREAM("\n============================================\n"
//                             << "货架分配结果:\n"
//                             << " 水果 (" << toChinese("fruit") << ") -> 货架 ID: " << shelf_map_results["fruit"] << "\n"
//                             << " 蔬菜 (" << toChinese("vegetable") << ") -> 货架 ID: " << shelf_map_results["vegetable"] << "\n"
//                             << " 甜点 (" << toChinese("dessert") << ") -> 货架 ID: " << shelf_map_results["dessert"] << "\n"
//                             << "============================================\n");
//         }
//         else
//         {
//             ROS_ERROR("货架信息二维码返回的 ID 数组大小不足 (预期 >= 3)。实际大小: %ld", qr_srv.response.id.size());
//         }
//     }

//     ros::Duration(0.5).sleep(); 
//     ROS_INFO("二维码扫描结束。Phase 4 完成。");
// }
// else
// {
//     ROS_WARN(" TEB 导航失败或超时。跳过二维码扫描。");
// }

// ros::Duration(1.0).sleep();

    
// // ------------------------------------------------------------------
// // === Phase 5: 使用 move_base 导航到下一个目标点 (-3.18, 2.36) ===
// // ------------------------------------------------------------------

// ROS_INFO("=== Phase 5: 开始导航到下一个目标点 (-3.18, 2.36) ===");

// double goal_x_p5 = -3.18;
// double goal_y_p5 = 2.36;
// // 假设继续保持车头朝向地图上方 (正 Y 轴)
// double goal_yaw_p5 = M_PI / 2.0; 

// // 1. 设置导航目标
// move_base_msgs::MoveBaseGoal goal_p5;
// goal_p5.target_pose.header.frame_id = "map";
// goal_p5.target_pose.header.stamp = ros::Time::now();

// // 位置
// goal_p5.target_pose.pose.position.x = goal_x_p5;
// goal_p5.target_pose.pose.position.y = goal_y_p5;

// // 朝向 (Yaw 转换为四元数)
// tf::Quaternion q_p5 = tf::createQuaternionFromYaw(goal_yaw_p5);
// goal_p5.target_pose.pose.orientation.x = q_p5.x();
// goal_p5.target_pose.pose.orientation.y = q_p5.y();
// goal_p5.target_pose.pose.orientation.z = q_p5.z();
// goal_p5.target_pose.pose.orientation.w = q_p5.w();

// // 2. 发送导航目标
// ac.sendGoal(goal_p5);
// ROS_INFO("Phase 5 导航目标已发送 (X=%.2f, Y=%.2f, Yaw=%.2f)。等待导航完成...", goal_x_p5, goal_y_p5, goal_yaw_p5);

// // 3. 等待导航结果 (阻塞)
// // 设置超时时间为 60 秒
// bool p5_finished = ac.waitForResult(ros::Duration(60.0)); 

// // 4. 检查结果
// if (p5_finished &&
//     ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
// {
//     ROS_INFO("✅ Phase 5 导航成功到达最终目标点 (-3.18, 2.36)！");
// }
// else
// {
//     ROS_WARN("⚠️ Phase 5 导航失败或超时！");
// }

// ros::Duration(1.0).sleep();

//     // ------------------------------------------------------------------
//     // === Phase 6: Rotate 90 degrees Right (Towards Map X+) ===
//     // ------------------------------------------------------------------
    
//     ROS_INFO("=== Phase 6: Rotate 90 degrees Right (Towards Map RIGHT) ===");

//     angular_speed = -0.5; // 负值表示顺时针/向右
//     rotation_duration = TARGET_ANGLE_90 / std::abs(angular_speed); 
    
//     rotate_open_loop(vel_pub, angular_speed, rotation_duration);
//     ros::Duration(1.0).sleep(); 


// ------------------------------------------------------------------
    // === Phase 5: 使用 TEB + move_base 导航到目标点 (-1.38, 2.24) ===
    // ------------------------------------------------------------------

    ROS_INFO("=== Phase 5: 使用 TEB 导航前往 (-1.38, 2.24), 车头向右 (0度) ===");

    // 1. 设置目标点参数
    double target_x_p5 = -1.38;
    double target_y_p5 = 2.30;
    // 车头向右 = 正 X 轴方向 = 0.0 弧度
    // (如果是向左则为 M_PI，向上为 M_PI/2，向下为 -M_PI/2)
    double target_yaw_p5 = 0.0; 

    move_base_msgs::MoveBaseGoal goal_p5;
    goal_p5.target_pose.header.frame_id = "map";
    goal_p5.target_pose.header.stamp = ros::Time::now();

    // 2. 设置位置
    goal_p5.target_pose.pose.position.x = target_x_p5;
    goal_p5.target_pose.pose.position.y = target_y_p5;

    // 3. 设置姿态 (将欧拉角转换为四元数)
    tf::Quaternion q_p5 = tf::createQuaternionFromYaw(target_yaw_p5);
    goal_p5.target_pose.pose.orientation.x = q_p5.x();
    goal_p5.target_pose.pose.orientation.y = q_p5.y();
    goal_p5.target_pose.pose.orientation.z = q_p5.z();
    goal_p5.target_pose.pose.orientation.w = q_p5.w();

    // 4. 发送目标
    // 注意：ac (MoveBaseClient) 已经在 main 函数开头声明，此处直接使用
    ac.sendGoal(goal_p5);
    ROS_INFO("Phase 5 导航目标已发送 (X=%.2f, Y=%.2f, Yaw=%.2f)。等待到达...", target_x_p5, target_y_p5, target_yaw_p5);

    // 5. 等待结果 (超时时间设为 60 秒，可根据距离调整)
    bool p5_finished = ac.waitForResult(ros::Duration(60.0));

    // 6. 检查结果
    if (p5_finished && ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        ROS_INFO("Phase 5 导航成功到达目标点 (-1.38, 2.24)！");
    }
    else
    {
        ROS_WARN("Phase 5 导航失败或超时！");
    }

    ros::Duration(1.0).sleep();


    // ------------------------------------------------------------------
    // === Phase 6: FINAL Rotate 90 degrees Right (新要求) ===
    // ------------------------------------------------------------------
    
    ROS_INFO("=== Phase 6: FINAL Rotate 90 degrees Right ===");

    // 使用 Phase 4 的参数，再次向右旋转
    angular_speed = -0.5; // 负值表示顺时针/向右
    rotation_duration = TARGET_ANGLE_90 *1.1/ std::abs(angular_speed); 
    
    rotate_open_loop(vel_pub, angular_speed, rotation_duration);

    // ============================================================
    // === Phase 7/8: 根据购物列表依次前往对应货架 A/B/C/D ===
    // ============================================================

    ROS_INFO("=== Phase 7: 开始根据购物任务前往对应货架 ===");

    // ------------------------------------------------------------
    // 定义货架坐标
    // ------------------------------------------------------------
    struct ShelfPose {
        double x, y, yaw;
    };




    std::map<int, ShelfPose> shelf_locations;

    shelf_locations[1] = {-2.00, 1.65,  M_PI/2};   // A
    shelf_locations[2] = {-2.00, 0.704,  M_PI/2};   // B
    shelf_locations[3] = {-0.704, 1.60,  M_PI/2};   // C
    shelf_locations[4] = {-0.654, 0.771,  M_PI/2};   // D

    // ------------------------------------------------------------
    // shopping_list 中有两个物品，例如 ["fruit", "vegetable"]
    // shelf_map_results["fruit"] => 1~4
    // ------------------------------------------------------------

    for (const auto& item : shopping_list)
    {
        if (shelf_map_results.find(item) == shelf_map_results.end()) {
            ROS_ERROR("未找到 %s 对应的货架信息！跳过。", item.c_str());
            continue;
        }

        int sid = shelf_map_results[item];  // 货架 ID 1~4

        if (shelf_locations.find(sid) == shelf_locations.end()) {
            ROS_ERROR("货架 ID %d 无有效坐标！跳过。", sid);
            continue;
        }

        ShelfPose target = shelf_locations[sid];

        ROS_WARN_STREAM("\n----------------------------------------\n"
                        << "前往货架 " << sid << " 执行任务\n"
                        << "物品: " << item << "\n"
                        << "目标坐标: (" << target.x << ", " << target.y 
                        << "), yaw=" << target.yaw << "\n"
                        << "----------------------------------------\n");

    // ------------------------------------------------------------
    // 设置导航目标
    // ------------------------------------------------------------
    move_base_msgs::MoveBaseGoal goalShelf;
    goalShelf.target_pose.header.frame_id = "map";
    goalShelf.target_pose.header.stamp = ros::Time::now();

    goalShelf.target_pose.pose.position.x = target.x;
    goalShelf.target_pose.pose.position.y = target.y;

    tf::Quaternion qShelf = tf::createQuaternionFromYaw(target.yaw);
    goalShelf.target_pose.pose.orientation.x = qShelf.x();
    goalShelf.target_pose.pose.orientation.y = qShelf.y();
    goalShelf.target_pose.pose.orientation.z = qShelf.z();
    goalShelf.target_pose.pose.orientation.w = qShelf.w();

    // ------------------------------------------------------------
    // 发送导航
    // ------------------------------------------------------------
    ROS_INFO("navigating to shelf ID %d ...", sid);
    ac.sendGoal(goalShelf);

    bool finished = ac.waitForResult(ros::Duration(60.0));

    if (finished && ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        ROS_WARN("reached shelf %d！", sid);

        // 等待检测结果
            ros::Rate rate(10); // 10 Hz
            bool detected = false;
            while (ros::ok() && !detected)
            {
                ros::spinOnce();
                if (!detected_objects.empty())
                {
                    // 只取第一个检测结果
                    detection_msgs::BoundingBox first_detection = detected_objects[0];
                    ROS_INFO("detected object:%s,probability:%.2f", first_detection.Class.c_str(), first_detection.probability);
                    detected = true;
                    all_detected_items.push_back(first_detection.Class);
                    play_pickup_voice(first_detection.Class);
                }
                rate.sleep();
            }
    }
    else
    {
        ROS_ERROR("导航至货架 %d 失败或超时！跳过该物品。", sid);
        continue;
    }

    ros::Duration(1.0).sleep();  // 停车等待
}

ROS_INFO("=== Phase 7/8: 所有购物任务完成 ===");


// ------------------------------------------------------------------
// === Phase 9: 使用 TEB + move_base 导航到目标点2 (-3.28, 3.31) ===
// ------------------------------------------------------------------

ROS_INFO("=== Phase 9: 使用 TEB 导航前往 (-3.28, 3.31), 车头向左 (180度) ===");

// 1. 设置目标点2参数
double target_x_p7 = -3.38;
double target_y_p7 = 3.31;
// 车头向左 = 负 X 轴方向 = M_PI 弧度
double target_yaw_p7 = M_PI;

move_base_msgs::MoveBaseGoal goal_p7;
goal_p7.target_pose.header.frame_id = "map";
goal_p7.target_pose.header.stamp = ros::Time::now();

// 2. 设置位置
goal_p7.target_pose.pose.position.x = target_x_p7;
goal_p7.target_pose.pose.position.y = target_y_p7;

// 3. 设置姿态 (将欧拉角转换为四元数)
tf::Quaternion q_p7 = tf::createQuaternionFromYaw(target_yaw_p7);
goal_p7.target_pose.pose.orientation.x = q_p7.x();
goal_p7.target_pose.pose.orientation.y = q_p7.y();
goal_p7.target_pose.pose.orientation.z = q_p7.z();
goal_p7.target_pose.pose.orientation.w = q_p7.w();

// 4. 发送目标
// 注意：ac (MoveBaseClient) 已经在 main 函数开头声明，此处直接使用
ac.sendGoal(goal_p7);
ROS_INFO("Phase 9 导航目标已发送 (X=%.2f, Y=%.2f, Yaw=%.2f)。等待到达...", target_x_p7, target_y_p7, target_yaw_p7);

// 5. 等待结果 (超时时间设为 60 秒，可根据距离调整)
bool p7_finished = ac.waitForResult(ros::Duration(60.0));

// 6. 检查结果
if (p7_finished && ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
{
    ROS_INFO("Phase 9 导航成功到达目标点2 (-3.28, 3.31)");
}
else
{
    ROS_WARN("Phase 9 导航失败或超时！");
}

ros::Duration(1.0).sleep();
// ============================================================
// === 在 Phase 9 结束后调用采购任务完成语音播报 ===
// ============================================================

ROS_INFO("=== 开始采购任务完成语音播报 ===");

// 确保小车完全停止
vel_pub.publish(stop_cmd);
ros::Duration(0.5).sleep();

// 调用采购任务完成语音播报函数
play_shopping_complete_voice(all_detected_items);

ROS_INFO("=== 采购任务完成语音播报结束 ===");
    
    
//     // ------------------------------------------------------------------
//     // 任务序列全部结束，最终停车
//     // ------------------------------------------------------------------
//     ROS_INFO("Mission sequence finished. Final stop.");
//     vel_pub.publish(stop_cmd);
//     ros::Duration(0.1).sleep();
//     vel_pub.publish(stop_cmd);
     return 0;
 }
