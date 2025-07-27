#pragma once
#include <memory>
#include <chrono>
#include <cmath>
#include <iostream>
#include <Eigen/Geometry>
#include <unordered_map>
#include <std_msgs/Float64.h>

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "uav_utils/trajectory.hpp"
#include "uav_utils/quickhull.hpp"
#include "uav_utils/geo_utils.hpp"

//该可视化类使用方法
namespace visualizer 
{//                                     话题名        话题名所绑定的Publisher
using PublisherMap = std::unordered_map<std::string, ros::Publisher>;
enum Color {WHITE, RED, GREEN, BLUE, YELLOW, GREENBLUE, PURPLE, PINK, ORANGE, BLACK};

class Visualizer 
{
private:
  ros::NodeHandle nh_;
  PublisherMap publisher_map_;
  ros::Publisher constantPub_;

  //通过枚举对marker颜色直接赋值
  void setMarkerColor(visualization_msgs::Marker& marker,  //输入输出都是marker: 输入一个marker,修改属性后再返回
                      Color color = BLUE,                  //默认颜色
                      double a = 1)                        //透明度
  {
    marker.color.a = a;
    switch (color) 
    {
      case WHITE:
        marker.color.r = 1;
        marker.color.g = 1;
        marker.color.b = 1;
        break;
      case RED:
        marker.color.r = 1;
        marker.color.g = 0;
        marker.color.b = 0;
        break;
      case GREEN:
        marker.color.r = 0;
        marker.color.g = 1;
        marker.color.b = 0;
        break;
      case BLUE:
        marker.color.r = 0;
        marker.color.g = 0;
        marker.color.b = 1;
        break;
      case YELLOW:
        marker.color.r = 1;
        marker.color.g = 1;
        marker.color.b = 0;
        break;
      case GREENBLUE:
        marker.color.r = 0;
        marker.color.g = 1;
        marker.color.b = 1;
        break;
      case PURPLE:
        marker.color.r = 1;
        marker.color.g = 0;
        marker.color.b = 1;
        break;
      case PINK:
        marker.color.r = 1.0;
        marker.color.g = 0.41;
        marker.color.b = 0.71;
        break;
      case ORANGE:
        marker.color.r = 1.0;
        marker.color.g = 0.647;
        marker.color.b = 0.0;
        break;
      case BLACK:
        marker.color.r = 0.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        break;
    }
  }

  //通过RGB值对marker颜色赋值
  void setMarkerColor(visualization_msgs::Marker& marker,   //输入输出都是marker: 输入一个marker,修改属性后再返回
                      double a, double r, double g, double b) 
  {
    marker.color.a = a;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
  }

  //设置marker的尺寸,1代表就是1m
  void setMarkerScale(visualization_msgs::Marker& marker,   //输入输出都是marker: 输入一个marker,修改属性后再返回
                      const double& x, const double& y, const double& z) 
  {
    marker.scale.x = x;
    marker.scale.y = y;
    marker.scale.z = z;
  }

  //设置marker的位置(姿态默认)
  void setMarkerPose(visualization_msgs::Marker& marker,
                     const double& x, const double& y, const double& z) 
  {
    marker.pose.position.x = x;
    marker.pose.position.y = y;
    marker.pose.position.z = z;
    marker.pose.orientation.w = 1;
    marker.pose.orientation.x = 0;
    marker.pose.orientation.y = 0;
    marker.pose.orientation.z = 0;
  }

  //设置marker的位置 + 姿态
  void setMarkerPose(visualization_msgs::Marker& marker,
                     const double& x, const double& y, const double& z,
                     const Eigen::Matrix3d& R) 
  {
    marker.pose.position.x = x;
    marker.pose.position.y = y;
    marker.pose.position.z = z;
    Eigen::Quaterniond r(R);
    marker.pose.orientation.w = r.w();
    marker.pose.orientation.x = r.x();
    marker.pose.orientation.y = r.y();
    marker.pose.orientation.z = r.z();
  }

public:
  Visualizer(ros::NodeHandle& nh) : nh_(nh) {}

  //可视化一个球;
  void visualizeBall(const Eigen::Vector3d& c,                     //点的坐标信息
                     const double r = 0.2,                         //显示点的直径
                     const Color color = GREEN,                     //显示点的颜色
                     const std::string& topic = "ball_visual")     //发布的话题名(rviz订阅该话题即显示)                   
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub = nh_.advertise<visualization_msgs::Marker>(topic, 10);
      publisher_map_[topic] = pub;                  //添加到publisher_map_队列中
    }

    visualization_msgs::Marker marker;
    marker.header.frame_id = "world";
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::ADD;
    setMarkerColor(marker, color, 0.5);
    setMarkerScale(marker, 2.0 * r, 2.0 * r, 2.0 * r);
    setMarkerPose(marker, c[0], c[1], c[2]);
    marker.header.stamp = ros::Time::now();
    publisher_map_[topic].publish(marker);
  }

  //可视化多个球
  void visualizeBalls(const std::vector<Eigen::Vector3d>& balls,  //点列数组
                      const double r = 1.0,                       //球的直径
                      const Color color = BLUE,                   //显示的圆的半径
                      const std::string& topic = "balls_visual")  //发布的话题名(rviz订阅该话题即显示)
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub =
          nh_.advertise<visualization_msgs::MarkerArray>(topic, 10);
      publisher_map_[topic] = pub;
    }

    visualization_msgs::Marker marker;
    marker.header.frame_id = "world";
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.id = 0;
    setMarkerColor(marker, color, 1.0);

    visualization_msgs::MarkerArray marker_array;
    marker_array.markers.reserve(balls.size() + 1);
    marker.action = visualization_msgs::Marker::DELETEALL;
    marker_array.markers.push_back(marker);
    marker.action = visualization_msgs::Marker::ADD;

    for (size_t i = 0; i < balls.size(); i++)
    {
      setMarkerPose(marker, balls[0].x(), balls[1].y(), balls[2].z());
      setMarkerScale(marker, 2.0 * r, 2.0 * r, 2.0 * r);
      marker_array.markers.push_back(marker);
      marker.id++;
    }
    publisher_map_[topic].publish(marker_array);
  }

  //可视化点云
  void visualizePointCloud(const pcl::PointCloud<pcl::PointXYZ>& pc,
                           const std::string& topic = "pointcloud_visual") 
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub = nh_.advertise<sensor_msgs::PointCloud2>(topic, 10);
      publisher_map_[topic] = pub;
    }

    pcl::PointCloud<pcl::PointXYZ> point_cloud;
    sensor_msgs::PointCloud2 point_cloud_msg;
    point_cloud.reserve(pc.size());
    for (const auto& pt : pc) 
    {
      point_cloud.points.emplace_back(pt.x, pt.y, pt.z);
    }
    pcl::toROSMsg(point_cloud, point_cloud_msg);

    point_cloud_msg.header.frame_id = "world";
    point_cloud_msg.header.stamp = ros::Time::now();
    publisher_map_[topic].publish(point_cloud_msg);
  }

  //将输入的点云sensor_msgs::PointCloud2设置为指定的经度
  void visualizeEnhancedPCL(const sensor_msgs::PointCloud2ConstPtr& cloud_msg,
                            const std::string& topic = "enhancedPcl") 
  { 
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub = nh_.advertise<sensor_msgs::PointCloud2>(topic, 10);
      publisher_map_[topic] = pub;
    }

     // 用户自定义分辨率
    double newResolu = 0.05;  // 可以修改为用户需要的精度值

    // 将 sensor_msgs::PointCloud2 转换为 PCL 格式
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*cloud_msg, *cloud);

    // 输出点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr enhanced_cloud(new pcl::PointCloud<pcl::PointXYZ>());

    // 遍历每两个相邻点，插值生成新点
    for (size_t i = 0; i < cloud->points.size() - 1; ++i)
    {
        pcl::PointXYZ p1 = cloud->points[i];
        pcl::PointXYZ p2 = cloud->points[i + 1];

        // 添加原始点
        enhanced_cloud->points.push_back(p1);

        // 计算两点之间的距离
        double dx = p2.x - p1.x;
        double dy = p2.y - p1.y;
        double dz = p2.z - p1.z;
        double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

        // 插入额外点
        int num_points_to_insert = std::ceil(distance / newResolu) - 1;
        for (int j = 1; j <= num_points_to_insert; ++j)
        {
            pcl::PointXYZ new_point;
            double ratio = j / static_cast<double>(num_points_to_insert + 1);
            new_point.x = p1.x + ratio * dx;
            new_point.y = p1.y + ratio * dy;
            new_point.z = p1.z + ratio * dz;
            enhanced_cloud->points.push_back(new_point);
        }
    }

    // 添加最后一个点
    enhanced_cloud->points.push_back(cloud->points.back());

    // 设置输出点云的元信息
    enhanced_cloud->width = enhanced_cloud->points.size();
    enhanced_cloud->height = 1;  // 表示无序点云
    enhanced_cloud->is_dense = true;

    // 转换回 sensor_msgs::PointCloud2
    sensor_msgs::PointCloud2 enhanced_cloud_msg;
    pcl::toROSMsg(*enhanced_cloud, enhanced_cloud_msg);

    enhanced_cloud_msg.header.frame_id = "world";
    enhanced_cloud_msg.header.stamp = ros::Time::now();
    publisher_map_[topic].publish(enhanced_cloud_msg);
  }


  //可视化箭头,箭头始末位置p0--p1
  void visualizeArrow(const Eigen::Vector3d& p0, 
                      const Eigen::Vector3d& p1, 
                      const Color& color = BLUE,
                      const std::string& topic = "arrow_visual") 
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end())    //unordeRED_map中没找到topic,则新建立一个;
    {
      ros::Publisher pub = nh_.advertise<visualization_msgs::Marker>(topic, 10);
      publisher_map_[topic] = pub;      //建立一个publisher并加入map
    }

    visualization_msgs::Marker arrow_msg;
    arrow_msg.type = visualization_msgs::Marker::ARROW;
    arrow_msg.action = visualization_msgs::Marker::ADD;
    arrow_msg.header.frame_id = "world";
    arrow_msg.id = 0;
    arrow_msg.points.resize(2);

    setMarkerPose(arrow_msg, 0, 0, 0);
    setMarkerScale(arrow_msg, 0.15, 0.1, 0);
    setMarkerColor(arrow_msg, color);

    arrow_msg.points[0].x = p0[0];
    arrow_msg.points[0].y = p0[1];
    arrow_msg.points[0].z = p0[2];
    arrow_msg.points[1].x = p1[0];
    arrow_msg.points[1].y = p1[1];
    arrow_msg.points[1].z = p1[2];
    publisher_map_[topic].publish(arrow_msg);
  }
  //可视化一系列箭头
  void visualizeArrows(const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& arrows,
                       const Color& color = BLUE,
                       const double a = 1,
                       const std::string& topic = "arrows_visual")
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub =
          nh_.advertise<visualization_msgs::MarkerArray>(topic, 10);
      publisher_map_[topic] = pub;
    }

    visualization_msgs::Marker clear_previous_msg;
    clear_previous_msg.action = visualization_msgs::Marker::DELETEALL;
    visualization_msgs::Marker arrow_msg;
    arrow_msg.type = visualization_msgs::Marker::ARROW;
    arrow_msg.action = visualization_msgs::Marker::ADD;
    arrow_msg.header.frame_id = "world";
    arrow_msg.id = 0;
    arrow_msg.points.resize(2);
    setMarkerPose(arrow_msg, 0, 0, 0);
    setMarkerScale(arrow_msg, 0.02, 0.05, 0);
    setMarkerColor(arrow_msg, color, a);
    visualization_msgs::MarkerArray arrow_list_msg;
    arrow_list_msg.markers.reserve(arrows.size() + 1);
    arrow_list_msg.markers.push_back(clear_previous_msg);

    for (const auto& arrow : arrows) 
    {
      arrow_msg.points[0].x = arrow.first[0];
      arrow_msg.points[0].y = arrow.first[1];
      arrow_msg.points[0].z = arrow.first[2];
      arrow_msg.points[1].x = arrow.second[0];
      arrow_msg.points[1].y = arrow.second[1];
      arrow_msg.points[1].z = arrow.second[2];
      arrow_list_msg.markers.push_back(arrow_msg);
      arrow_msg.id += 1;
    }
    publisher_map_[topic].publish(arrow_list_msg);
  }

  //可视化线段对,每个线段的始末分别为pairline中的元素
  void visualizePairLines(const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& pairlines,
                          const std::string& topic = "pairlines_visual")
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub = nh_.advertise<visualization_msgs::Marker>(topic, 10);
      publisher_map_[topic] = pub;
    }

    visualization_msgs::Marker marker;
    marker.header.frame_id = "world";
    marker.type = visualization_msgs::Marker::LINE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    setMarkerPose(marker, 0, 0, 0);
    setMarkerColor(marker, GREENBLUE, 1);
    setMarkerScale(marker, 0.02, 0.02, 0.02);
    marker.points.resize(2 * pairlines.size());
    
    for (size_t i = 0; i < pairlines.size(); ++i) 
    {
      marker.points[2 * i + 0].x = pairlines[i].first[0];
      marker.points[2 * i + 0].y = pairlines[i].first[1];
      marker.points[2 * i + 0].z = pairlines[i].first[2];
      marker.points[2 * i + 1].x = pairlines[i].second[0];
      marker.points[2 * i + 1].y = pairlines[i].second[1];
      marker.points[2 * i + 1].z = pairlines[i].second[2];
    }
    publisher_map_[topic].publish(marker);
  }

  //可视化点列,或用于可视化前端搜索出来的waypts点;
  void visualizeWaypoints(const std::vector<Eigen::Vector3d>& waypoints,
                          const Color& color = ORANGE,
                          const std::string& topic = "waypoints_visual")
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub = nh_.advertise<visualization_msgs::Marker>(topic, 10);
      publisher_map_[topic] = pub;
    }
    
    visualization_msgs::Marker point_list;
    point_list.header.frame_id = "world";
    point_list.type = visualization_msgs::Marker::SPHERE_LIST;
    point_list.action = visualization_msgs::Marker::ADD;
    point_list.id = 0;
    setMarkerPose(point_list, 0, 0, 0);
    setMarkerScale(point_list, 0.15, 0.15, 0.15);
    setMarkerColor(point_list, color);
    
    for (size_t i = 0; i < waypoints.size(); i++)
    {   
        geometry_msgs::Point temp;
        temp.x = waypoints[i].x();
        temp.y = waypoints[i].y();
        temp.z = waypoints[i].z();
        point_list.points.push_back(temp);
    }
    publisher_map_[topic].publish(point_list);
  }

  void visualizeWaypoints2(const std::vector<std::vector<Eigen::Vector3d>>& wayPoints,
                          const Color& color = WHITE,
                          const std::string& topic = "waypoints2_visual") 
  {
      auto got = publisher_map_.find(topic);
      if (got == publisher_map_.end()) 
      {
          ros::Publisher pub = nh_.advertise<visualization_msgs::Marker>(topic, 10);
          publisher_map_[topic] = pub;
      }

      visualization_msgs::Marker sphere_list;
      sphere_list.header.frame_id = "world";
      sphere_list.type = visualization_msgs::Marker::SPHERE_LIST;
      sphere_list.action = visualization_msgs::Marker::ADD;
      sphere_list.id = 0;
      setMarkerPose(sphere_list, 0, 0, 0);
      setMarkerScale(sphere_list, 0.2, 0.2, 0.2);
      setMarkerColor(sphere_list, color);

      for (size_t i = 0; i < wayPoints.size(); ++i) 
      {
          for (size_t j = 0; j < wayPoints[i].size(); ++j) 
          {
              Eigen::Vector3d point = wayPoints[i][j];
              geometry_msgs::Point temp;
              temp.x = point.x();
              temp.y = point.y();
              temp.z = point.z();
              // 这里可以对 temp 进行其他处理，例如存储或发布
              sphere_list.points.push_back(temp);

          }
      }
      
      if (!sphere_list.points.empty()) 
      { // 确保不为空
          publisher_map_[topic].publish(sphere_list);
      } 
      // else {
      //     ROS_WARN("No points to publish for topic: %s", topic.c_str());
      // }
      publisher_map_[topic].publish(sphere_list);
  }

  //可视化三维点构成的轨迹,即将相邻的Eigen::Vector3d点连成线段
  void visualizePath(const std::vector<Eigen::Vector3d>& path,
                     const std::string& topic = "path_visual") 
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub = nh_.advertise<nav_msgs::Path>(topic, 10);
      publisher_map_[topic] = pub;
    }
    
    nav_msgs::Path path_msg;
    geometry_msgs::PoseStamped tmpPose;
    tmpPose.header.frame_id = "world";
    for (const auto& pt : path) 
    {
      tmpPose.pose.position.x = pt[0];
      tmpPose.pose.position.y = pt[1];
      tmpPose.pose.position.z = pt[2];
      path_msg.poses.push_back(tmpPose);
    }
    path_msg.header.frame_id = "world";
    path_msg.header.stamp = ros::Time::now();
    publisher_map_[topic].publish(path_msg);      //topic作为key,搜索对应的ros::Publisher,然后进行发布;
  }
  
  //可视化一段多项式轨迹,即将相邻的Eigen::Vector3d点连成线段
  void visualizeTraj(const Trajectory<5>& traj,
                     const std::string& topic = "traj_visual") 
  {
    std::vector<Eigen::Vector3d> path;
    auto duration = traj.getTotalDuration();
    for (double t = 0; t < duration; t += 0.01) 
    {
      path.push_back(traj.getPos(t));
    }
    visualizePath(path, topic);
  }

  //(常用)可视化多段多项式轨迹,轨迹优化出来的多是多段多项式的组合
  void visualizeTrajs(const std::vector<Trajectory<5>>& traj_list,
                      const std::string& topic = "trajs_visual") 
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub =
          nh_.advertise<visualization_msgs::MarkerArray>(topic, 10);
      publisher_map_[topic] = pub;
    }

    visualization_msgs::Marker clear_previous_msg;
    clear_previous_msg.action = visualization_msgs::Marker::DELETEALL;
    visualization_msgs::Marker path_msg;

    path_msg.type = visualization_msgs::Marker::LINE_STRIP;
    path_msg.action = visualization_msgs::Marker::ADD;
    path_msg.header.frame_id = "world";
    path_msg.id = 0;
    setMarkerPose(path_msg, 0, 0, 0);
    setMarkerScale(path_msg, 0.02, 0.05, 0);

    visualization_msgs::MarkerArray path_list_msg;
    path_list_msg.markers.reserve(1 + traj_list.size());
    path_list_msg.markers.push_back(clear_previous_msg);
    double a_step = 0.8 / traj_list.size();
    double a = 0.1;
    geometry_msgs::Point p_msg;

    for (const auto& traj : traj_list) 
    {
      setMarkerColor(path_msg, WHITE, a);
      a = a + a_step;
      path_msg.points.clear();
      for (double t = 0; t < traj.getTotalDuration(); t += 0.01) 
      {
        auto p = traj.getPos(t);
        p_msg.x = p.x();
        p_msg.y = p.y();
        p_msg.z = p.z();
        path_msg.points.push_back(p_msg);
      }
      path_list_msg.markers.push_back(path_msg);
      path_msg.id += 1;
    }
    publisher_map_[topic].publish(path_list_msg);
  }

  //可视化以min和max为顶点的矩形框
  void visualizeCuboid(const Eigen::Vector3d& min, 
                       const Eigen::Vector3d& max, 
                       const Color& color = ORANGE,
                       const std::string& topic = "cuboid_visual") 
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub = nh_.advertise<visualization_msgs::Marker>(topic, 10);
      publisher_map_[topic] = pub;
    }

    Eigen::Vector3d center = (min + max) / 2.0;
    Eigen::Vector3d size = max - min;
    visualization_msgs::Marker marker;
    marker.header.frame_id = "world";  // 使用合适的参考坐标系
    marker.header.stamp = ros::Time::now();
    marker.ns = "cuboid";
    marker.id = 0;  // marker的唯一ID，如果发布多个marker需要不同的ID
    marker.type = visualization_msgs::Marker::CUBE;
    marker.action = visualization_msgs::Marker::ADD;

    setMarkerPose(marker, center.x(), center.y(), center.z());
    setMarkerScale(marker, size.x(), size.y(), size.z());
    setMarkerColor(marker, color, 0.2);

    // 发布Marker
    marker.lifetime = ros::Duration(0);  // 设置Marker的持续时间，0表示永远存在
    publisher_map_[topic].publish(marker);
  }

  //可视化一系列矩形框
  void visualizeCuboids(const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& cuboids, 
                        const Color& color = ORANGE,
                        const double a = 0.4,
                        const std::string& topic = "cuboids_visual") 
  {   
      auto got = publisher_map_.find(topic);
      if (got == publisher_map_.end()) 
      {
        ros::Publisher pub = nh_.advertise<visualization_msgs::MarkerArray>(topic, 50);
        publisher_map_[topic] = pub;
      }

      visualization_msgs::MarkerArray marker_array;
      int id = 0;  // 用于标记每个Marker的唯一ID
      for (const auto& cuboid : cuboids) 
      {
          visualization_msgs::Marker marker;
          // 设置Marker的基本属性 `
          marker.header.frame_id = "world";  // 根据实际需求设置frame_id
          marker.header.stamp = ros::Time::now();
          marker.ns = "cuboids";
          marker.id = id++;
          marker.type = visualization_msgs::Marker::CUBE;
          marker.action = visualization_msgs::Marker::ADD;

          // 立方体尺寸为max和min之间的差
          Eigen::Vector3d size = cuboid.second - cuboid.first;
          Eigen::Vector3d center = (cuboid.first + cuboid.second) / 2.0;
          // 设置立方体的中心点坐标为min和max的中点
          setMarkerPose(marker, center.x(), center.y(), center.z());
          setMarkerScale(marker, fabs(size.x()), fabs(size.y()), fabs(size.z()));
          setMarkerColor(marker, color, a);  //0.2为透明度
          // 将Marker添加到MarkerArray
          marker_array.markers.push_back(marker);
      }
      // 发布Marker
      publisher_map_[topic].publish(marker_array);
  }

  //可视化凸多面体,多面体采用Eigen::MatrixX4d表示;
  void visualizePolytopes(const std::vector<Eigen::MatrixX4d> &hPolys,
                          const std::string& topic1 = "polytope_mesh_visual",
                          const std::string& topic2 = "polytope_edge_visual")
  {   
      auto got1 = publisher_map_.find(topic1);
      if (got1 == publisher_map_.end()) 
      {
        ros::Publisher pub1 = nh_.advertise<visualization_msgs::Marker>(topic1, 1000);
        publisher_map_[topic1] = pub1;
      }

      auto got2 = publisher_map_.find(topic2);
      if (got2 == publisher_map_.end()) 
      {
        ros::Publisher pub2 = nh_.advertise<visualization_msgs::Marker>(topic2, 50);
        publisher_map_[topic2] = pub2;
      }

      // Due to the fact that H-representation cannot be directly visualized
      // We first conduct vertex enumeration of them, then apply quickhull
      // to obtain triangle meshs of polyhedra
      //初始化三行0列
      Eigen::Matrix3Xd mesh(3, 0), curTris(3, 0), oldTris(3, 0);
      for (size_t id = 0; id < hPolys.size(); id++)
      {
          oldTris = mesh;
          Eigen::Matrix<double, 3, -1, Eigen::ColMajor> vPoly;
          geo_utils::enumerateVs(hPolys[id], vPoly);

          quickhull::QuickHull<double> tinyQH;
          const auto polyHull = tinyQH.getConvexHull(vPoly.data(), vPoly.cols(), false, true);
          const auto &idxBuffer = polyHull.getIndexBuffer();
          int hNum = idxBuffer.size() / 3;

          curTris.resize(3, hNum * 3);
          for (int i = 0; i < hNum * 3; i++)
          {
              curTris.col(i) = vPoly.col(idxBuffer[i]);
          }
          mesh.resize(3, oldTris.cols() + curTris.cols());
          mesh.leftCols(oldTris.cols()) = oldTris;
          mesh.rightCols(curTris.cols()) = curTris;
      }

      // RVIZ support tris for visualization
      visualization_msgs::Marker meshMarker, edgeMarker;

      meshMarker.id = 0;
      meshMarker.header.stamp = ros::Time::now();
      meshMarker.header.frame_id = "world";
      meshMarker.pose.orientation.w = 1.00;
      meshMarker.action = visualization_msgs::Marker::ADD;
      meshMarker.type = visualization_msgs::Marker::TRIANGLE_LIST;
      meshMarker.ns = "mesh";

      setMarkerColor(meshMarker, 0.20, 0.0, 0.0, 1.0);
      setMarkerScale(meshMarker, 1.0, 1.0, 1.0);

      edgeMarker = meshMarker;
      edgeMarker.type = visualization_msgs::Marker::LINE_LIST;
      edgeMarker.ns = "edge";
      setMarkerColor(edgeMarker, 1.0, 0.0, 1.0, 1.0);
      edgeMarker.scale.x = 0.02;
      geometry_msgs::Point point;

      int ptnum = mesh.cols();

      for (int i = 0; i < ptnum; i++)
      {   
          point.x = mesh(0, i);
          point.y = mesh(1, i);
          point.z = mesh(2, i);
          meshMarker.points.push_back(point);
      }

      for (int i = 0; i < ptnum / 3; i++)
      {
          for (int j = 0; j < 3; j++)
          {
              point.x = mesh(0, 3 * i + j);
              point.y = mesh(1, 3 * i + j);
              point.z = mesh(2, 3 * i + j);
              edgeMarker.points.push_back(point);
              point.x = mesh(0, 3 * i + (j + 1) % 3);
              point.y = mesh(1, 3 * i + (j + 1) % 3);
              point.z = mesh(2, 3 * i + (j + 1) % 3);
              edgeMarker.points.push_back(point);
          }
      }
      publisher_map_[topic1].publish(meshMarker);
      publisher_map_[topic2].publish(edgeMarker);
      return;
  }

  void speedPub(const Trajectory<5>& traj,      //规划好的轨迹
                const double trajStamp,         //轨迹的起始时间戳
                const std::string& topic = "speed_visual")
  {
    auto got = publisher_map_.find(topic);
    if (got == publisher_map_.end()) 
    {
      ros::Publisher pub = nh_.advertise<std_msgs::Float64>(topic, 1000);
      publisher_map_[topic] = pub;                  //添加到publisher_map_队列中
    }

    const double delta = ros::Time::now().toSec() - trajStamp;
    if (delta > 0.0 && delta < traj.getTotalDuration())
    {   
        double speed = traj.getVel(delta).norm();
        // std::cout << "getTotalDuration is " << traj.getTotalDuration() <<std::endl;
        // std::cout << "speed is " << speed <<std::endl;
        std_msgs::Float64 speedMsg;
        speedMsg.data = speed;
        publisher_map_[topic].publish(speedMsg);
    }
  }


  void constantValuePub(const double& value,
                        const std::string& topic = "velocity")
  {
      auto got = publisher_map_.find(topic);
      if (got == publisher_map_.end()) 
      {
        ros::Publisher pub = nh_.advertise<visualization_msgs::Marker>(topic, 1000);
        publisher_map_[topic] = pub;                  //添加到publisher_map_队列中
      }

      std_msgs::Float64 constantValue;
      constantValue.data = value;
      publisher_map_[topic].publish(constantValue);
  }

  //数据类型转换:Eigen::Vector4d  ----->  Eigen::Vector3d
  void vec4dTo3d(const std::vector<Eigen::Vector4d>& wayPoints4d, std::vector<Eigen::Vector3d>& wayPoints3d) 
  {
      // 清空目标向量，以确保没有旧数据
      wayPoints3d.clear();

      // 遍历wayPoints4d并提取前三维到wayPoints
      for (const auto& obs : wayPoints4d) 
      {
          Eigen::Vector3d point(obs.x(), obs.y(), obs.z());
          wayPoints3d.push_back(point);
      }
  }

};

}
