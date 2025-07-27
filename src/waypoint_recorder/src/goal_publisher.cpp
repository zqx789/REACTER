#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <yaml-cpp/yaml.h>
#include <Eigen/Dense>
#include <fstream>
#include <vector>

bool loadGoalsFromYaml(const std::string& file_path, std::vector<Eigen::Vector3d>& goals) {
    YAML::Node config = YAML::LoadFile(file_path);
    if (!config["goals"]) {
        ROS_ERROR("YAML file does not contain 'goals' key.");
        return false;
    }

    for (const auto& goal : config["goals"]) {
        Eigen::Vector3d point;
        point.x() = goal[0].as<double>();
        point.y() = goal[1].as<double>();
        point.z() = goal[2].as<double>();
        goals.push_back(point);
    }

    return true;
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "goal_publisher");
    ros::NodeHandle nh;

    // 获取 YAML 文件路径
    std::string yaml_path;
    nh.param<std::string>("goal_yaml_path", yaml_path, "");

    // 加载坐标点
    std::vector<Eigen::Vector3d> goals;
    if (!loadGoalsFromYaml(yaml_path, goals)) {
        ROS_ERROR("Failed to load goals from YAML file.");
        return -1;
    }

    // 发布2D Nav Goal
    ros::Publisher goal_pub = nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 10);
    ros::Rate rate(5); // 每隔1秒发布一个新目标
    ros::Duration(1.0).sleep();  // 暂停1秒
    for (const auto& goal : goals) {
        geometry_msgs::PoseStamped goal_msg;
        goal_msg.header.frame_id = "world";
        goal_msg.header.stamp = ros::Time::now();
        goal_msg.pose.position.x = goal.x();
        goal_msg.pose.position.y = goal.y();
        goal_msg.pose.position.z = goal.z();
        goal_msg.pose.orientation.w = 1.0; // 默认朝向

        ROS_INFO("Publishing goal: x=%f, y=%f, z=%f", goal.x(), goal.y(), goal.z());
        goal_pub.publish(goal_msg);
        rate.sleep();
    }

    ROS_INFO("All goals published.");

    return 0;
}
