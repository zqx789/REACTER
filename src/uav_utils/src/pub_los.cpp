#include <Eigen/Eigen>
#include <vector>
#include <algorithm>
#include <iostream>
#include <nav_msgs/Path.h>
#include <std_msgs/Empty.h>
#include <atomic>
#include <cstddef>
#include <std_msgs/Float64.h>

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include "quadrotor_msgs/PolyTraj.h"
#include "uav_utils/visualizer.hpp"

Eigen::Vector3d cur_drone_pos_, 
                last_drone_pos_,
                cur_target_pos_;
std::shared_ptr<visualizer::Visualizer> visPtr_;          
std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> visLine_;

ros::Subscriber odomSub_,
                targetOdomSub_;
ros::Timer cmdTimer_;
ros::Publisher trackDistPub_;

bool odom_flag_, target_odom_flag_;
// 定时器回调函数
void cmdCallback(const ros::TimerEvent& e) 
{   
    if (!odom_flag_ || !target_odom_flag_)
    {
        return;
    }
    
        //显示line of sight
    Eigen::Vector3d temp_bearing = cur_drone_pos_ - last_drone_pos_;
    if (temp_bearing.norm() > 0.3)
    {   
        // 获取在xoy平面的投影
        visLine_.emplace_back(cur_drone_pos_, cur_target_pos_);
        last_drone_pos_ = cur_drone_pos_;
    }
    visPtr_ ->visualizeArrows(visLine_, visualizer::RED, 0.5, "visLine");
    double tracking_dist = (cur_drone_pos_ - cur_target_pos_).norm();
    // double tracking_dist = 10.0;
    std_msgs::Float64 msg;
    msg.data = tracking_dist;
    trackDistPub_.publish(msg);
}

void odomCallbck(const nav_msgs::Odometry& msg) 
{   
    if (!odom_flag_)
    {
       odom_flag_ = true;   
    }
    cur_drone_pos_.x() = msg.pose.pose.position.x;
    cur_drone_pos_.y() = msg.pose.pose.position.y;
    cur_drone_pos_.z() = msg.pose.pose.position.z;
}

void targetOdomCallbck(const nav_msgs::Odometry& msg)
{   
    if (!target_odom_flag_)
    {
       target_odom_flag_ = true;   
    }
    cur_target_pos_.x() = msg.pose.pose.position.x;
    cur_target_pos_.y() = msg.pose.pose.position.y;
    cur_target_pos_.z() = msg.pose.pose.position.z;
}

int main(int argc, char** argv) 
{
    // 初始化 ROS 节点
    ros::init(argc, argv, "pub_los");
    ros::NodeHandle nh;

    odom_flag_ = target_odom_flag_ = false;
    cur_drone_pos_.setZero();
    last_drone_pos_.setZero();
    visLine_.clear();
    visPtr_  = std::make_shared<visualizer::Visualizer>(nh);

    odomSub_ = nh.subscribe("/drone0/odom", 10, odomCallbck);
    targetOdomSub_ = nh.subscribe("/target/odom", 10, targetOdomCallbck);
    trackDistPub_ = nh.advertise<std_msgs::Float64>("/tracking_dist", 1000);
    
    cmdTimer_ = nh.createTimer(ros::Duration(0.1), cmdCallback);
    ros::spin();
    return 0;
}