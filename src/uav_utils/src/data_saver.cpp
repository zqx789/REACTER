#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <vector>
#include <fstream>
#include <iostream>

// 定义全局变量 filename
std::string filename = "/home/zqx/paper_data/Original_data/pia/data_saver/relative_angle.csv";  // 默认文件名

// 用于存储接收到的数据
std::vector<double> pos;

// 保存数据到CSV文件的函数
void saveToCSV(const std::vector<double>& data, 
               const std::string& filename, 
               bool displayValue = false)
{   
    if (data.empty())
    {
        ROS_INFO("No data in queue");
        return;
    }
    
    std::ofstream file(filename);
    if (!file.is_open())
    {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }

    file << "value\n";             // 写入标题行
    for (const auto& val : data)   // 写入数据
    {
        file << val << "\n";
    }
    
    file.close();
    std::cout << "Data saved to " << filename << std::endl;
}

// 回调函数，接收 Float64 类型数据
void floatCallback(const std_msgs::Float64::ConstPtr& msg)
{
    // 将收到的数据存储到 pos 向量中
    pos.push_back(msg->data);

    // 使用全局变量 filename
    saveToCSV(pos, filename);  // 使用全局变量中的文件名保存数据
}

int main(int argc, char** argv)
{
    // 初始化 ROS 节点
    ros::init(argc, argv, "data_saver_node");
    ros::NodeHandle nh;
    pos.clear();

    // 获取参数服务器中的 filename 参数
    if (ros::param::get("filename", filename))  // 获取 filename 参数
    {
        ROS_INFO("Using filename: %s", filename.c_str());  // 输出日志，确认读取到的文件名
    }
    else
    {
        ROS_WARN("No filename parameter set. Using default.");
    }

    // 订阅话题
    ros::Subscriber sub = nh.subscribe("float_topic", 10, floatCallback);

    // 循环等待消息
    ros::spin();

    return 0;
}
