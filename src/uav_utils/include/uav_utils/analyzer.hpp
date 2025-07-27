#ifndef ANALYZER_HPP
#define ANALYZER_HPP

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <memory>
#include <functional>
#include <plan_env/sdf_map.h>
#include <Eigen/Dense>
#include <std_msgs/Float64.h>
#include <fstream>
#include <vector>
#include <iostream>

#include "uav_utils/visualizer.hpp"
#include "uav_utils/raycaster.hpp"
#include "uav_utils/tool_function.hpp"

namespace analyzer
{

class Analyzer
{
private:
    double cx, cy, fx, fy, 
           cam_width, cam_height, h_fov, v_fov;  
    double camBoundWidth_, camBoundHeight_;
    double camDepth_;
    ros::Time time_init;

private:
    ros::NodeHandle nh_;
    ros::Subscriber drone_odom_sub_,
                    target_odom_sub_;
    ros::Publisher trackDistPub_,
                   relaAnglePub_,
                   occVoxelPub_;
    int occluCount_,
        totalOccluCount_,
        belowDistCount_,
        aboveDistCount_,
        totalDistCount_;
    int coutOutlierHeatMap;
    bool recordFlag;

    nav_msgs::Odometry drone_odom_;
    nav_msgs::Odometry target_odom_;
    std::vector<Eigen::Vector3d> targetInCams;
    std::vector<Eigen::Vector3d> droneVelInCams;
    std::vector<int> countOccupiedVoxel;

    std::vector<double> tracking_dist_, relative_angle_;

    ros::Timer timer_;
    std::shared_ptr<plan_env::SDFMap> sdf_map_;
    Eigen::Vector3d drone_position_,
                    drone_velocity_, 
                    target_position_,
                    target_velocity_;
    Eigen::Matrix4d droneCam2World,
                    droneCam2Body;

    std::shared_ptr<visualizer::Visualizer> visPtr_;                  

public:
    Analyzer(ros::NodeHandle& nh, std::shared_ptr<plan_env::SDFMap> sdf_map)
        : nh_(nh), sdf_map_(sdf_map)
    {   
        occluCount_ = 0;
        totalOccluCount_ = 0;
        belowDistCount_ = 0;
        aboveDistCount_ = 0;
        totalDistCount_ = 0;
        coutOutlierHeatMap = 0;
        countOccupiedVoxel.clear();
        droneVelInCams.clear();
        tracking_dist_.clear();
        relative_angle_.clear();
        time_init = ros::Time::now();
        recordFlag = false;

        nh_.getParam("/common_use/cx", cx);
        nh_.getParam("/common_use/cy", cy);
        nh_.getParam("/common_use/fx", fx);
        nh_.getParam("/common_use/fy", fy);
        nh_.getParam("/local_sensing/cam_width", cam_width);
        nh_.getParam("/local_sensing/cam_height", cam_height);
        nh_.getParam("/common_use/sensing_range", camDepth_);

        
        toolFunction::computeFOV(cx, cy, fx, fy, cam_width, cam_height, h_fov, v_fov);
        std::cout << "h_fov is: " << h_fov <<std::endl;
        std::cout << "v_fov is: " << v_fov <<std::endl;

        camBoundWidth_ = std::tan(toolFunction::degToRad(h_fov) / 2.0) * camDepth_;
        camBoundHeight_ = std::tan(toolFunction::degToRad(v_fov) / 2.0) * camDepth_;
        std::cout << "camBoundWidth_ is: " << camBoundWidth_ <<std::endl;
        std::cout << "camBoundHeight_ is: " << camBoundHeight_ <<std::endl;

        droneCam2Body << 0.0, 0.0,  1.0, 0.1,
                         1.0, 0.0,  0.0, 0.0,
                         0.0, 1.0,  0.0, 0.0,
                         0.0, 0.0,  0.0, 1.0;
        
        drone_position_.setZero();
        target_position_.setZero();
        target_velocity_.setZero();

        visPtr_ = std::make_shared<visualizer::Visualizer>(nh_);
        drone_odom_sub_ = nh_.subscribe("/odom", 50, &Analyzer::droneOdometryCallback, this);
        target_odom_sub_ = nh_.subscribe("/target/odom", 50, &Analyzer::targetOdometryCallback, this);

        timer_ = nh_.createTimer(ros::Duration(0.1), &Analyzer::analyzeCallback, this);

        trackDistPub_ = nh_.advertise<std_msgs::Float64>("/tracking_dist", 1000);
        relaAnglePub_ = nh_.advertise<std_msgs::Float64>("/relative_angle", 1000);
        occVoxelPub_ = nh_.advertise<std_msgs::Float64>("/occupied_voxel", 1000);
    }

    void droneOdometryCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {   
        drone_odom_ = *msg;
        drone_position_ = Eigen::Vector3d(msg->pose.pose.position.x,
                                          msg->pose.pose.position.y,
                                          msg->pose.pose.position.z);
        drone_velocity_ = Eigen::Vector3d(msg->twist.twist.linear.x,
                                          msg->twist.twist.linear.y,
                                          msg->twist.twist.linear.z);
    }

    void targetOdometryCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {   
        target_odom_ = *msg;
        target_position_ = Eigen::Vector3d(msg->pose.pose.position.x,
                                           msg->pose.pose.position.y,
                                           msg->pose.pose.position.z);

        target_velocity_ = Eigen::Vector3d(msg->twist.twist.linear.x,
                                           msg->twist.twist.linear.y,
                                           msg->twist.twist.linear.z);    
    }

    void analyzeCallback(const ros::TimerEvent& event)
    {   
        double elapse_time = (ros::Time::now() - time_init).toSec();
        if (elapse_time > 30 && target_velocity_.norm() < 0.03)
        {
            saveToFile(tracking_dist_, relative_angle_, "/home/zqx/paper_data/Original_data/pia1/pia_TD_RA.csv");
            saveToCSV(targetInCams, "/home/zqx/paper_data/Original_data/pia1/pia_targetPosInCams.csv");
            saveToCSV(droneVelInCams, "/home/zqx/paper_data/Original_data/pia1/pia_droneVelInCams.csv");
            saveToCSV(countOccupiedVoxel,"/home/zqx/paper_data/Original_data/pia1/pia_occupiedVoxel.csv");
        }
        
        if (target_velocity_.norm() < 0.03)
        {
            return;
        }
        
        Eigen::Vector3d cur_drone_pos = drone_position_;
        Eigen::Vector3d cur_target_pos = target_position_;
        Eigen::Vector3d cur_target_vel = target_velocity_;

        
        double tracking_dist = (cur_drone_pos - cur_target_pos).norm();
        if (tracking_dist > 5.5)
        {
            aboveDistCount_ ++;
        }
        
        if (tracking_dist < 0.3)
        {
            belowDistCount_ ++;
        }
        totalDistCount_ ++;

        double aboveDistRatio = static_cast<double> (aboveDistCount_) / totalDistCount_;
        double belowDistRatio = static_cast<double> (belowDistCount_) / totalDistCount_;
        double outOfRangeRatio = aboveDistRatio + belowDistRatio;
        ROS_INFO_THROTTLE(1.0, "Above Dist Ratio is %f:", aboveDistRatio);
        ROS_INFO_THROTTLE(1.0, "Below Dist Ratio is %f:", belowDistRatio);
        ROS_INFO_THROTTLE(1.0, "Out of Range Ratio ratio is %f:", outOfRangeRatio);

        std_msgs::Float64 msg;
        msg.data = tracking_dist;
        trackDistPub_.publish(msg);
        tracking_dist_.push_back(tracking_dist);

        
        Eigen::Vector3d bearing_vec = cur_target_pos - cur_drone_pos;
        
        Eigen::Vector2d bearing_vec_xy(bearing_vec.x(), bearing_vec.y());
        Eigen::Vector2d target_velocity_xy(cur_target_vel.x(), cur_target_vel.y());

        
        double cos_theta = bearing_vec_xy.dot(target_velocity_xy) / (bearing_vec_xy.norm() * target_velocity_xy.norm());
        if (cos_theta < -1.0) cos_theta = -1.0;                                  
        if (cos_theta > 1.0) cos_theta = 1.0;
        double rela_angle =  std::acos(cos_theta) * 180.0 / M_PI;           

        std_msgs::Float64 msg1;
        msg1.data = rela_angle;
        relaAnglePub_.publish(msg1);
        relative_angle_.push_back(rela_angle);
        pubPosAndVelProjection();
        pubOccVoxelNum();
    }

    void pubOccVoxelNum()
    {
        std_msgs::Float64 msg;
        int countNum = sdf_map_ -> countOccVoxelNum();
        countOccupiedVoxel.push_back(countNum);
        msg.data = countNum;
        occVoxelPub_.publish(msg);
    }

    void pubRelativeAngle()
    {   
        Eigen::Vector3d bearing_vec = target_position_ - drone_position_;

        
        Eigen::Vector2d bearing_vec_xy(bearing_vec.x(), bearing_vec.y());
        Eigen::Vector2d target_velocity_xy(target_velocity_.x(), target_velocity_.y());

        
        double cos_theta = bearing_vec_xy.dot(target_velocity_xy) / (bearing_vec_xy.norm() * target_velocity_xy.norm());
        if (cos_theta < -1.0) cos_theta = -1.0;                                  
        if (cos_theta > 1.0) cos_theta = 1.0;
        double relaAngle =  std::acos(cos_theta) * 180.0 / M_PI;           

        std_msgs::Float64 msg;
        msg.data = relaAngle;
        relaAnglePub_.publish(msg);
    }

    void pubOccluRatio()
    {
        std::vector<Eigen::Vector3i> castedPointsIndex;
        raycast::RayCaster(sdf_map_ ->pos2idx(drone_position_), sdf_map_ ->pos2idx(target_position_), castedPointsIndex);

        for (auto& pointIndex : castedPointsIndex)
        {   
            Eigen::Vector3d castedPoint = sdf_map_ -> idx2pos(pointIndex);
            if (sdf_map_ -> isOccupied(castedPoint))
            {   
                occluCount_ ++;
                break;
            }
        }
        totalOccluCount_ ++;
        double occlu_ratio = static_cast<double> (occluCount_) / totalOccluCount_;
        ROS_INFO_THROTTLE(1.0, "Current occlusion ratio is %f:", occlu_ratio);
    }

    void pubPosAndVelProjection()
    {   
        Eigen::Matrix4d droneBody2World = Eigen::Matrix4d::Identity();   
        Eigen::Vector3d request_position;
        Eigen::Quaterniond request_pose;

        request_position.x() = drone_odom_.pose.pose.position.x;
        request_position.y() = drone_odom_.pose.pose.position.y;
        request_position.z() = drone_odom_.pose.pose.position.z;
        request_pose.x() = drone_odom_.pose.pose.orientation.x;
        request_pose.y() = drone_odom_.pose.pose.orientation.y;
        request_pose.z() = drone_odom_.pose.pose.orientation.z;
        request_pose.w() = drone_odom_.pose.pose.orientation.w;

        droneBody2World.block<3, 3>(0, 0) = request_pose.toRotationMatrix();
        droneBody2World(0, 3) = request_position(0);
        droneBody2World(1, 3) = request_position(1);
        droneBody2World(2, 3) = request_position(2);
        droneCam2World = droneBody2World * droneCam2Body; 
        
        Eigen::Vector4d target_homo;                                        
        target_homo << target_position_, 1.0;                      
        Eigen::Matrix4d droneWorld2Cam = droneCam2World.inverse();          
        Eigen::Vector4d targetInCamHomo = droneWorld2Cam * target_homo;     
        
        Eigen::Vector3d tempTarget;
        tempTarget(0) = targetInCamHomo(0);
        tempTarget(1) = targetInCamHomo(1);
        tempTarget(2) = targetInCamHomo(2);
        targetInCams.push_back(tempTarget);

        if (fabs(tempTarget.x()) > camBoundWidth_ || fabs(tempTarget.y()) > camBoundHeight_)
        {
            coutOutlierHeatMap ++;
            ROS_INFO_THROTTLE(1.0, "coutOutlierHeatMap is: %f",coutOutlierHeatMap);
        }
        
        Eigen::Matrix3d rotMatCam2World = droneCam2World.block<3,3>(0,0);
        Eigen::Vector3d velInCam = rotMatCam2World.transpose() * drone_velocity_;
        droneVelInCams.push_back(velInCam);
    }

    void saveToFile(const std::vector<double>& data1,
                    const std::vector<double>& data2, 
                    const std::string& filename)
    {   
        if (data1.empty() || data2.empty()) 
        {
            ROS_INFO("One or more input data vectors are empty.");
            return;
        }
        
        if (data1.size() != data2.size()) 
        {
            std::cerr << "Error: Input data vectors must have the same size!" << std::endl;
            return;
        }

        std::ofstream file(filename);
        if (!file.is_open()) 
        {
            std::cerr << "Failed to open file: " << filename << std::endl;
            return;
        }
        
        file << "data1,data2\n";
        for (size_t i = 0; i < data1.size(); ++i) 
        {
            file << data1[i] << ","
                << data2[i] << "\n";
        }

        file.close();
        std::cout << "Data saved to " << filename << std::endl;
    }

    void saveToCSV(const std::vector<int>& data, 
                   const std::string& filename)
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

        file << "value\n";             
        for (const auto& val : data)   
        {
            file << val << "\n";
        }

        file.close();
        std::cout << "Data saved to " << filename << std::endl;
    }

    void saveToCSV(const std::vector<Eigen::Vector3d>& data, 
                   const std::string& filename)
    {   
        if (data.size() < 2)
        {
            ROS_INFO("No data in queue");
        }
        
        std::ofstream file(filename);
        if (!file.is_open())
        {
            std::cerr << "Failed to open file: " << filename << std::endl;
            return;
        }

        file << "x,y,z \n";             
        for (const auto& point : data)  
        {
            file << point.x() << "," 
                 << point.y() << "," 
                 << point.z() << "\n";
        }
       
        file.close();
        std::cout << "Data saved to " << filename << std::endl;
    }

};
}

#endif 