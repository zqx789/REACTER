#ifndef _OBSCLUSTER_FINDER_H_
#define _OBSCLUSTER_FINDER_H_

#include <ros/ros.h>
#include <Eigen/Eigen>
#include <Eigen/Eigenvalues>
#include <Eigen/Dense>
#include <memory>
#include <vector>
#include <list>
#include <deque>
#include <utility>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <tuple>  
#include <mutex>
#include <atomic>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/search.h>
#include <pcl/search/kdtree.h>
#include <pcl/features/normal_3d.h>
#include <pcl/segmentation/region_growing.h>
#include <pcl/filters/voxel_grid.h>
#include <nav_msgs/Odometry.h>

#include <plan_env/sdf_map.h>
#include <plan_env/raycast.h>
#include <plan_env/edt_environment.h>
#include "uav_utils/visualizer.hpp"

using std::shared_ptr;
using std::unique_ptr;

class RayCaster;

namespace odi_construct {
class SDFMap;
class PerceptionUtils;
class MapROS;

struct ObsCluster 
{
  int id_;                                         
  std::vector<Eigen::Vector3d> cells_;             
  std::vector<Eigen::Vector3d> filtered_cells_;
  Eigen::Vector3d box_min_, box_max_, geo_center_;
};

class ObsClusterFinder{

private:
  int minCellInCluster;                           
  double cornerHorizonDist,
         cornerZDist;

private:
  int obsClusterCount_;
  double resolution_;     
  int downSample;
  std::mutex obsclusters_mutex;                   
  Eigen::Vector3d update_min_, update_max_;

  std::list<ObsCluster> obsclusters_;                                            
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> obscluster_vector_;   
  std::vector<char> obscluster_flag_,                                            
                    tmp_obsclusters_;
  std::atomic_flag obscluster_lock_ = ATOMIC_FLAG_INIT;
  
  Eigen::Vector3d box_infla;
  Eigen::Vector3d target_box_min_, target_box_max_;
  std::list<ObsCluster> corner_obscluster_;
  std::deque<std::list<ObsCluster>> history_obscluster_;
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> corner_obster_pairs_; 

  std::vector<ObsCluster*> overlapClusters_;                     
  std::shared_ptr<visualizer::Visualizer> visPtr_;               

  ros::NodeHandle nh_;
  ros::Timer cmdTimer_, visTimer_;
  ros::Subscriber predictSub_,
                  odomSub_,
                  targetOdomSub_,
                  pclSub_;
  nav_msgs::Odometry odom_, target_odom_; 
  
  Eigen::Vector3d cur_drone_pos_,
                  cur_target_pos_, cur_target_vel_;

public:
  ObsClusterFinder(){}
  ~ObsClusterFinder(){}
  void init(ros::NodeHandle& nh);
  void getParams(ros::NodeHandle& nh);

  void searchObsClusters(); 
  void expandObsCluster(const Eigen::Vector3i& first);
  void computeObsClusterInfo(ObsCluster& ftr); 
  void mergeTwoObsCluster(ObsCluster& ftr1, const ObsCluster& ftr2);
  bool haveOverlap(const Eigen::Vector3d& min1, const Eigen::Vector3d& max1, const Eigen::Vector3d& min2, const Eigen::Vector3d& max2);
  void downsample(const vector<Eigen::Vector3d>& cluster_in, vector<Eigen::Vector3d>& cluster_out); 
  void overlapRecheck();
  void convertObsClusters(const std::list<ObsCluster>& obsclusters_,
                          std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& data);

  int toadr(const Eigen::Vector3i& idx);
  inline bool isUnknown(const Eigen::Vector3i& idx);
  inline bool isKnownFree(const Eigen::Vector3i& idx);
  inline bool isKnownOccupied(const Eigen::Vector3i& idx);
  inline vector<Eigen::Vector3i> allNeighbors(const Eigen::Vector3i& voxel); 

  void cmdCallback(const ros::TimerEvent& e);
  void visCallback(const ros::TimerEvent& e);
  void odomCallbck(const nav_msgs::Odometry& odom); 
  void targetOdomCallbck(const nav_msgs::Odometry& odom);

  shared_ptr<plan_env::SDFMap> sdf_map_;                            
  std::list<ObsCluster> getObsCluster();
  std::pair<bool, int> cornerDection(int M); 
  std::pair<bool, int> checkBoxRelVel(const std::list<ObsCluster>& corner_obscluster_, 
                                      const Eigen::Vector3d& cur_target_vel_,
                                      const Eigen::Vector3d& point); 
  shared_ptr<plan_env::SDFMap> getMap();
}; 

}
#endif