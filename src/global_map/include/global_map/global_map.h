#ifndef _VOXELMAP_H
#define _VOXELMAP_H

#include <Eigen/Eigen>
#include <ros/ros.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <memory>
#include <random>

#include "gcopter/voxel_map.hpp"

namespace global_map {

class globalMap {
private:
  double resolution;              
  double dilateRadius;            
  std::vector<double> mapBound;   
  Eigen::Vector3d offset_;        
  Eigen::Vector3i mapSize_;       
  std::shared_ptr<voxel_map::VoxelMap> voxelMapPtr_; 

  ros::NodeHandle nh_;
  ros::Subscriber voxelMapSub_;

public:
    globalMap(){}
    ~globalMap(){}
    void init(ros::NodeHandle& nh);
    void mapParamInitialize();
    void mapCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg);

};

}
#endif