#ifndef _TRACK_MANAGER_H_
#define _TRACK_MANAGER_H_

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
#include "poly_prediction/poly_prediction.h"
#include "odi_construct/obscluster_finder.h"
#include "path_planning/path_planning.h"
#include "traj_optimize/traj_optimize.h"
#include "uav_utils/analyzer.hpp"

using std::vector;

namespace track_manager {

class trackManager 
{
private:
    int maxPastObserNum,               
        maxFurtPredicNum;
    int replanFreq,
        replanTimeHorizon;             
    int traj_id_;
    double displayDist,         
           radius;              

    enum PlannerStatus
    {
      INITIALIZATION = 0,
      REPLANNING = 1,
      EMERGENCY = 2
    };
    
    PlannerStatus planner_status_;
    Eigen::Vector3d last_drone_pos_;                
    Eigen::Vector3d cur_drone_pos_, cur_drone_vel_,
                    cur_target_pos_,cur_target_vel_;
    double replanThresDist;
    Eigen::Vector3d hover_state_;

    std::vector<path_planning::FrontEndPts> frontEndMsg_;      
    std::vector<Eigen::Vector3d> frontEndPts_;                 
    target_prediction::PredictionArray predictMsg_;            
    std::vector<Eigen::Vector3d> predictPts_;                  
    std::vector<std::pair<double ,double>> xiPairMsg_;         

    Trajectory<5> planning_traj_,
                  planned_traj_;         

    bool odom_received_, target_odom_received_,
         first_plan_, hover_flag_, emergency_flag_;
    std::vector<Eigen::Vector3d> local_cloud_;
    ros::NodeHandle nh_;
    ros::Timer trackManagTimer_,
               visualizeTimer_,
               cmdTimer_;
    ros::Time last_replan_,
              cur_replan_,
              init_time_;           

    ros::Subscriber odomSub_,
                    targetOdomSub_,
                    pointCloudSub_,
                    detectSub_;   
    ros::Publisher frontend_path_pub_,
                   local_cloud_pub_, 
                   traj_pub_,
                   trackDistPub_;
    nav_msgs::Odometry odom_, target_odom_;
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> visLineTracing_;
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> visLineLateral_;
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> visLineParallel_;
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> visOcclusion_;

private:
    
    shared_ptr<plan_env::SDFMap> sdf_map_;                          
    std::shared_ptr<visualizer::Visualizer> visPtr_;                
    std::shared_ptr<path_planning::PathSearcher> pathSearcher_;     
    std::shared_ptr<traj_optimize::TrajOptimizer> trajOptimizer_;   
    std::shared_ptr<analyzer::Analyzer> analyzerPtr_;   
    std::string plannerStatusToString(const PlannerStatus& status); 
    void changePlannerStatus(const PlannerStatus& new_status); 
    void printPlannerStatus();
    void trackManagCallback(const ros::TimerEvent& e);

    void visualCallback(const ros::TimerEvent& e);
    void cmdCallback(const ros::TimerEvent& e);
    void odomCallbck(const nav_msgs::Odometry& msg);
    void targetOdomCallbck(const nav_msgs::Odometry &odom);
    void pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg); 

    void getParams(ros::NodeHandle& nh);
    void pubHoveringState(const Eigen::Vector3d& hover_p, const ros::Time& stamp); 
    void pubPolyTraj(const Trajectory<5>& traj, 
                     const double& yaw, 
                     const ros::Time& stamp);
public:
    trackManager(){}
    ~trackManager() {}
    void init(ros::NodeHandle& nh);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
    std::vector<Eigen::Vector3d> replanPoints_;

 };
}  

#endif