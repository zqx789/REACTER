#ifndef _PATH_PLANNING_H_
#define _PATH_PLANNING_H_

#include <Eigen/Eigen>
#include <vector>
#include <algorithm>
#include <iostream>
#include <nav_msgs/Path.h>
#include <std_msgs/Empty.h>
#include <atomic>
#include <cstddef>  
#include <atomic>
#include <cmath>
#include <unordered_set>
#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "odi_construct/obscluster_finder.h"
#include "odi_construct/random_sample.hpp"
#include "odi_construct/env_complexity.hpp"
#include "path_planning/graph_search.hpp"
#include "uav_utils/visualizer.hpp"

namespace path_planning {

struct FrontEndPts
{
    ros::Time time_stamp;
    Eigen::Vector3d position;
    FrontEndPts(const ros::Time& t, const Eigen::Vector3d& pos) : time_stamp(t), position(pos) {}
};

class PathSearcher 
{
private:
  double radiusMin_, 
         radiusMax_;                
  int viewptSampleNum_,              
      occluCheckNum_;                
      
  bool odom_received_, target_odom_received_;
  
  Eigen::Vector3d cur_drone_pos_,
                  cur_target_pos_,
                  cur_target_vel_;
  std::vector<double> xiVector_;

  ros::NodeHandle nh_;
  ros::Timer cmdTimer_;
  ros::Subscriber predictSub_,
                  odomSub_,
                  targetOdomSub_;
  ros::Publisher xiPub_; 
  ros::Time time_init_;
  nav_msgs::Odometry odom_,
                      target_odom_; 
  std::atomic_flag prediction_lock_ = ATOMIC_FLAG_INIT;
  
private:
  
  std::shared_ptr<poly_prediction::polyPredict> polyPredictPtr_;       
  std::shared_ptr<odi_construct::ObsClusterFinder> obsFinder_;        
  std::shared_ptr<odi_construct::EnvComplexityCal> envComCalPtr_;      
  std::shared_ptr<odi_construct::RandomSample> randSampler_;        
  std::shared_ptr<path_planning::GraphSearch> graphSearchPtr_;
  std::shared_ptr<visualizer::Visualizer> visPtr_;                      

  std::vector<std::vector<Eigen::Vector3d>> sampledViewpts_;            
  std::vector<FrontEndPts> frontEndPts_;                                
  std::vector<Eigen::Vector3d> frontEndWpts_;                           

public:
  PathSearcher(){}
  ~PathSearcher() {}
  void init(ros::NodeHandle& nh);
  void getParams(ros::NodeHandle& nh);

  bool conductPlanning(const Eigen::Vector3d& replan_drone_startpoint,     
                       const int& replanTimeHorizon,                       
                       std::vector<FrontEndPts>& frontEndMsg,              
                       target_prediction::PredictionArray& predictMsg,     
                       std::vector<std::pair<double ,double>>& xiPairMsg);
  void visCallback(const ros::TimerEvent& e);
  void odomCallbck(const nav_msgs::Odometry &odom);
  void targetOdomCallbck(const nav_msgs::Odometry &odom);
  std::vector<Eigen::Vector3d>& getFrontEndPath();

  void getCloudAroundRoute(const std::vector<Eigen::Vector3d>& route, 
                            double inflate_radius,     
                            double inflate_line,
                            std::vector<Eigen::Vector3d>& cloud);
  void frontEndMsgToPts(const std::vector<FrontEndPts>& frontEndMsg,
                        std::vector<Eigen::Vector3d>& frontEndPts);  
  void predArrayToPts(const target_prediction::PredictionArray& future_prediction,    
                      std::vector<Eigen::Vector3d>& prediction_pts);
  shared_ptr<plan_env::SDFMap> getMap();
  void saveToCSV(const std::vector<double>& data, 
                 const std::string& filename);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

 };
}  

#endif