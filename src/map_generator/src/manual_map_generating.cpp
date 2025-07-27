#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>
#include <iostream>
#include <unistd.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Vector3.h>
#include <math.h>
#include <nav_msgs/Odometry.h>
#include <ros/console.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <Eigen/Eigen>
#include <random>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <vector>

#include <Eigen/Dense>
#include <vector>
#include <algorithm>
#include <cmath>

using namespace std;
using namespace Eigen;

double _x_size, _y_size, _z_size;                       
double _z_limit, 
       _sensing_range,                                  
       _resolution,
       _sense_rate;
bool _map_ok = false,                                   
     _has_odom = false;                                 

vector<double> _state;                                  

ros::Publisher _local_map_pub,                          
               _global_map_pub;                         
ros::Subscriber _odom_sub;                              
ros::Timer _map_display;

ros::Time last_odom_stamp = ros::TIME_MAX;

pcl::KdTreeFLANN<pcl::PointXYZ> kdtreeLocalMap;         
vector<int> pointIdxRadiusSearch;                       
vector<float> pointRadiusSquaredDistance;               

pcl::PointCloud<pcl::PointXYZ> cloudMap;                
pcl::PointCloud<pcl::PointXYZ> globalCloudMap_pcl;      
pcl::PointCloud<pcl::PointXYZ> localCloudMap_pcl;       

sensor_msgs::PointCloud2 globalCloudMap_ros;            
sensor_msgs::PointCloud2 localCloudMap_ros;             
std::string file_name_;

struct DataSet 
{
    Eigen::Vector3d p1;
    Eigen::Vector3d p2;
    double height;
    double infla_size;
};

bool isPointInRectangle(const Eigen::Vector2d& p, const std::vector<Eigen::Vector2d>& rect_points) {
    if (rect_points.size() != 4) {
        return false;
    }

    auto crossProduct = [](const Eigen::Vector2d& a, const Eigen::Vector2d& b, const Eigen::Vector2d& c) {
        return (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x());
    };

    for (int i = 0; i < 4; ++i) {
        if (crossProduct(rect_points[i], rect_points[(i + 1) % 4], p) < 0) {
            return false;
        }
    }
    return true;
}

void reorderRectanglePoints(std::vector<Eigen::Vector2d>& rect_points) {
    
    Eigen::Vector2d center(0.0, 0.0);
    for (const auto& point : rect_points) {
        center += point;
    }
    center /= rect_points.size();
    std::vector<std::pair<double, Eigen::Vector2d>> angles;
    for (const auto& point : rect_points) {
        Eigen::Vector2d delta = point - center;
        double angle = std::atan2(delta.y(), delta.x());
        angles.emplace_back(angle, point);
    }

    std::sort(angles.begin(), angles.end(), [](const auto& left, const auto& right) {
        return left.first < right.first;
    });

    for (size_t i = 0; i < rect_points.size(); ++i) {
        rect_points[i] = angles[i].second;
    }
}

void SingleRectangleWallGenerate(const Eigen::Vector3d& p1,    
                                  const Eigen::Vector3d& p2,
                                  const double height, 
                                  const double infla_size)    
{    if (p1.z() != p2.z())
    {
        ROS_WARN("Invalid Rectangle Point Input ");
        return;
    }

    Eigen::Vector2d proj_p1(p1.x(), p1.y());
    Eigen::Vector2d proj_p2(p2.x(), p2.y());
    Eigen::Vector2d direction = (proj_p2 - proj_p1).normalized();
    Eigen::Vector2d ortho_direction(-direction.y(), direction.x());
    Eigen::Vector2d ortho_vec = ortho_direction * (infla_size / 2.0);
    std::vector<Eigen::Vector2d> rect_points = {
        proj_p1 + ortho_vec, 
        proj_p2 + ortho_vec, 
        proj_p2 - ortho_vec, 
        proj_p1 - ortho_vec  
    };

    reorderRectanglePoints(rect_points);

    int min_x = std::floor(std::min({rect_points[0].x(), rect_points[1].x(), rect_points[2].x(), rect_points[3].x()})/ _resolution);
    int max_x = std::ceil(std::max({rect_points[0].x(), rect_points[1].x(), rect_points[2].x(), rect_points[3].x()})/ _resolution);
    int min_y = std::floor(std::min({rect_points[0].y(), rect_points[1].y(), rect_points[2].y(), rect_points[3].y()})/ _resolution);
    int max_y = std::ceil(std::max({rect_points[0].y(), rect_points[1].y(), rect_points[2].y(), rect_points[3].y()})/ _resolution);
    int min_z = std::floor(std::min(p1.z(), p2.z())/_resolution);
    int max_z = std::ceil((std::max(p1.z(), p2.z()) + height)/ _resolution);

    pcl::PointXYZ pt;
    
    for (int x = min_x; x <= max_x; ++x) {
        for (int y = min_y; y <= max_y; ++y) {
            Eigen::Vector2d point((x + 0.5)*_resolution , (y + 0.5)*_resolution);
            if (isPointInRectangle(point, rect_points))
            {
                for (int z = min_z; z <= max_z; ++z) {
                pt.x = (x + 0.5) * _resolution + 1e-2;
                pt.y = (y + 0.5) * _resolution + 1e-2;
                pt.z = (z + 0.5) * _resolution + 1e-2;

                cloudMap.points.push_back(pt);      
                }
            }    
        }
    }    
}

void MultiWallGenerate(std::vector<DataSet>& point_pair){

    for (const auto& element : point_pair){
        SingleRectangleWallGenerate(element.p1, element.p2, element.height, element.infla_size);
    }

    std::cout << "The pointcloud size is " << cloudMap.points.size() << std::endl;
    cloudMap.width = cloudMap.points.size();             
    cloudMap.height = 1;
    cloudMap.is_dense = true;                            

    ROS_WARN("Finished generate random map ");
    kdtreeLocalMap.setInputCloud(cloudMap.makeShared()); 
    _map_ok = true;
}

void pubGlobalPoints() {
  
    if (!_map_ok) return;

    pcl::toROSMsg(cloudMap, globalCloudMap_ros);                              
    globalCloudMap_ros.header.frame_id = "world";
    _global_map_pub.publish(globalCloudMap_ros);
}

void pubLocalPoints() 
{
  if (!_map_ok || !_has_odom) return;
  pcl::PointCloud<pcl::PointXYZ> localMap;                            
  pcl::PointXYZ searchPoint(_state[0], _state[1], _state[2]);         
  pointIdxRadiusSearch.clear();
  pointRadiusSquaredDistance.clear();

  pcl::PointXYZ pt;
  if (isnan(searchPoint.x) || isnan(searchPoint.y) || isnan(searchPoint.z))  
    return;

  if (kdtreeLocalMap.radiusSearch(searchPoint, _sensing_range,               
                                  pointIdxRadiusSearch,
                                  pointRadiusSquaredDistance) > 0) 
  {
    for (size_t i = 0; i < pointIdxRadiusSearch.size(); ++i) {               
      pt = cloudMap.points[pointIdxRadiusSearch[i]];
      localMap.points.push_back(pt);}
  }
  localMap.width = localMap.points.size();
  localMap.height = 1;
  localMap.is_dense = true;

  pcl::toROSMsg(localMap, localCloudMap_ros);
  localCloudMap_ros.header.frame_id = "world";
  localCloudMap_ros.header.stamp = last_odom_stamp;
  _local_map_pub.publish(localCloudMap_ros);
}

void rcvOdometryCallbck(const nav_msgs::Odometry odom) {

  _has_odom = true;
  _state = {odom.pose.pose.position.x,
            odom.pose.pose.position.y,
            odom.pose.pose.position.z,
            odom.twist.twist.linear.x,
            odom.twist.twist.linear.y,
            odom.twist.twist.linear.z,
            0.0,
            0.0,
            0.0};
   last_odom_stamp = odom.header.stamp;
}

void load_data(const std::string& filename, std::vector<DataSet>& origin_data) {
    YAML::Node config = YAML::LoadFile(filename);

    for (const auto& node : config["data"]) {
        DataSet set;
        set.p1 = Eigen::Vector3d(node[0][0].as<double>(), node[0][1].as<double>(), node[0][2].as<double>());
        set.p2 = Eigen::Vector3d(node[1][0].as<double>(), node[1][1].as<double>(), node[1][2].as<double>());
        set.height = node[2].as<double>();
        set.infla_size = node[3].as<double>();
        origin_data.push_back(set);
    }
}

void rcvMapDisplayCallbck(const ros::TimerEvent&) {

    pubGlobalPoints();
    pubLocalPoints();
    ROS_INFO("Timer callback triggered.");
}

int main(int argc, char** argv) 
{
    ros::init(argc, argv,"manual_map_generating");   
    ros::NodeHandle n("~");

    n.param("/common_use/map_size_x", _x_size, 50.0);
    n.param("/common_use/map_size_y", _y_size, 50.0);
    n.param("/common_use/map_size_z", _z_size, 5.0);
    n.param("/common_use/resolution", _resolution, 0.15);
    n.param("/map_generator/sensing_rate", _sense_rate, 30.0);
    n.param("/map_generator/sensing_range", _sensing_range, 3.0);
    n.param("/map_generator/map_file", file_name_, std::string("/home/zqx/projects_tracking/gcopter/src/map_generator/config/wall2.yaml"));

    _z_limit = _z_size;
    std::vector<DataSet> origin_data;
    
    _odom_sub = n.subscribe("odom", 50, rcvOdometryCallbck);
    _global_map_pub = n.advertise<sensor_msgs::PointCloud2>("manual_global_cloud", 10);
    _local_map_pub = n.advertise<sensor_msgs::PointCloud2>("manual_local_cloud", 10);
    _map_display = n.createTimer(ros::Duration(5), rcvMapDisplayCallbck);

    try {
        load_data(file_name_, origin_data);
    } catch (const YAML::BadFile& e) 
    {
        std::cerr << "Failed to load YAML file: " << e.what() << std::endl;
        return 1;
    }
    ros::Duration(0.5).sleep();
    ros::Rate loop_rate(_sense_rate);
    MultiWallGenerate(origin_data);
    ros::spin();
}
