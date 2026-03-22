#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <zbar.h>

#include <qr_msgs/qr.h>     // 你的自定义服务
#include <vector>
#include <string>
#include <sstream>

class QRController
{
public:
    QRController(ros::NodeHandle &nh)
    {
        image_sub_ = nh.subscribe("/cam", 1, &QRController::imgCallback, this);
        service_   = nh.advertiseService("/qr/scan_qr", &QRController::serve, this);

        ROS_INFO("qr_node (C++) started");
    }

private:
    ros::Subscriber image_sub_;
    ros::ServiceServer service_;

    cv::Mat img_;

    /**
     * 图像回调
     */
    void imgCallback(const sensor_msgs::ImageConstPtr &msg)
    {
        try
        {
            img_ = cv_bridge::toCvCopy(msg, "bgr8")->image;
        }
        catch (...)
        {
            ROS_WARN("cv_bridge 转换失败");
        }
    }

    /**
     * QR 服务回调
     */
/**
 * QR 服务回调
 */
bool serve(qr_msgs::qr::Request &req, qr_msgs::qr::Response &res)
{
    res.id.clear();

    if (!req.start_calling)
    {
        ROS_INFO("start_calling = false，不扫描");
        res.success = false;
        return true;
    }

    if (img_.empty())
    {
        ROS_WARN("未收到图像");
        res.success = false;
        return true;
    }

    // ---------- 转灰度 ----------
    cv::Mat gray;
    cv::cvtColor(img_, gray, cv::COLOR_BGR2GRAY);

    // ---------- ZBar 扫描 ----------
    zbar::ImageScanner scanner;
    scanner.set_config(zbar::ZBAR_QRCODE, zbar::ZBAR_CFG_ENABLE, 1);

    zbar::Image zbar_img(gray.cols, gray.rows, "Y800",
                         gray.data, gray.cols * gray.rows);

    scanner.scan(zbar_img);

    for (auto symbol = zbar_img.symbol_begin();
         symbol != zbar_img.symbol_end(); ++symbol)
    {
        std::string data = symbol->get_data();
        ROS_INFO("检测到 QR 内容: %s", data.c_str());

        // ======================================
        // ① ---- 任务领取区 (fruit;vegetable)
        // --------------------------------------
        if (data.find(';') != std::string::npos)
        {
            std::stringstream ss(data);
            std::string item;

            while (std::getline(ss, item, ';'))
            {
                if (item == "fruit")       res.id.push_back(1);
                else if (item == "vegetable") res.id.push_back(2);
                else if (item == "dessert")   res.id.push_back(3);

                ROS_INFO("推入任务 ID: %s", item.c_str());
            }

            res.success = true;
            ROS_INFO("服务返回成功 (任务信息)，id 数组长度 = %ld", res.id.size());
            return true; // 识别到任务信息，立即返回
        }

        // ======================================
        // ② ---- 货架信息区 (A:dessert, B:fruit, C:vegetable) 
        // 修正：适配实际的“冒号”分隔符
        // --------------------------------------
        else if (data.find(':') != std::string::npos) // 现在使用冒号判断是否为货架信息
        {
            int fruit_shelf = -1;
            int vegetable_shelf = -1;
            int dessert_shelf = -1;

            std::stringstream ss(data);
            std::string token;

            // 默认使用空格分割（适用于 "A:dessert, B:fruit" 这种格式）
            while (ss >> token)
            {
                // 1. 移除 token 末尾的逗号 (,)，以防干扰解析
                if (!token.empty() && token.back() == ',')
                {
                    token.pop_back(); 
                }
                
                // 2. 查找实际的分隔符：冒号 (:)
                size_t pos = token.find(":");
                if (pos == std::string::npos) continue; // 找不到冒号，跳过

                std::string shelf = token.substr(0, pos); // 得到 A, B, C
                std::string item  = token.substr(pos+1);  // 得到 dessert, fruit, vegetable

                // 3. 确定货架编号 (sid)
                int sid = 0; // 货架编号 1 (A), 2 (B), 3 (C), 4 (D)
                if (shelf == "A") sid = 1;
                else if (shelf == "B") sid = 2;
                else if (shelf == "C") sid = 3;
                else if (shelf == "D") sid = 4;
                
                // 4. 根据物品名称，填充对应的货架编号 (fruit_shelf, vegetable_shelf, dessert_shelf)
                if (item.find("fruit") != std::string::npos) fruit_shelf = sid;
                else if (item.find("vegetable") != std::string::npos) vegetable_shelf = sid;
                else if (item.find("dessert") != std::string::npos) dessert_shelf = sid;

                ROS_INFO("识别货架条目: %s 包含 %s -> ID %d", shelf.c_str(), item.c_str(), sid);
            }

            // 统一返回格式：固定顺序 (水果, 蔬菜, 甜点)
            res.id.clear();
            res.id.push_back(fruit_shelf); // res.id[0] -> 水果货架号
            res.id.push_back(vegetable_shelf); // res.id[1] -> 蔬菜货架号
            res.id.push_back(dessert_shelf); // res.id[2] -> 甜点货架号
            
            ROS_INFO("最终货架分配: fruit=%d, vegetable=%d, dessert=%d", fruit_shelf, vegetable_shelf, dessert_shelf);

            res.success = true; // 识别到货架信息
            ROS_INFO("服务返回成功 (货架信息)，id 数组长度 = %ld", res.id.size());
            return true; // 识别到货架信息，立即返回
        }
        // // ======================================
        // // ② ---- 货架信息区 (A,fruit B,vegetable C,dessert)
        // // 修正：确保返回固定的 (水果货架, 蔬菜货架, 甜点货架) 顺序
        // // --------------------------------------
        // else if (data.find(',') != std::string::npos)
        // {
        //     int fruit_shelf = -1;
        //     int vegetable_shelf = -1;
        //     int dessert_shelf = -1;

        //     std::stringstream ss(data);
        //     std::string token;

        //     while (ss >> token)
        //     {
        //         size_t pos = token.find(",");
        //         if (pos == std::string::npos) continue;

        //         std::string shelf = token.substr(0, pos);
        //         std::string item  = token.substr(pos+1);

        //         int sid = 0; // 货架编号 1 (A), 2 (B), 3 (C), 4 (D)
        //         if (shelf == "A") sid = 1;
        //         else if (shelf == "B") sid = 2;
        //         else if (shelf == "C") sid = 3;
        //         else if (shelf == "D") sid = 4;
                
        //         // 根据物品名称，填充对应的货架编号
        //         if (item.find("fruit") != std::string::npos) fruit_shelf = sid;
        //         else if (item.find("vegetable") != std::string::npos) vegetable_shelf = sid;
        //         else if (item.find("dessert") != std::string::npos) dessert_shelf = sid;

        //         ROS_INFO("识别货架条目: %s 包含 %s -> ID %d", shelf.c_str(), item.c_str(), sid);
        //     }

        //     // 统一返回格式：固定顺序 (水果, 蔬菜, 甜点)
        //     res.id.clear();
        //     res.id.push_back(fruit_shelf);    // res.id[0] -> 水果货架号
        //     res.id.push_back(vegetable_shelf); // res.id[1] -> 蔬菜货架号
        //     res.id.push_back(dessert_shelf);  // res.id[2] -> 甜点货架号
            
        //     ROS_INFO("最终货架分配: fruit=%d, vegetable=%d, dessert=%d", fruit_shelf, vegetable_shelf, dessert_shelf);

        //     res.success = true; // 识别到货架信息
        //     ROS_INFO("服务返回成功 (货架信息)，id 数组长度 = %ld", res.id.size());
        //     return true; // 识别到货架信息，立即返回
        // }
    } // for 循环结束

    // 循环结束后仍未找到二维码
    ROS_WARN("二维码未识别");
    res.success = false;
    return true;
}
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "qr_node");
    ros::NodeHandle nh;

    QRController node(nh);

    ros::spin();
    return 0;
}
