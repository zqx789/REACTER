#include "ros/ros.h"
#include <string.h>
#include <eigen3/Eigen/Eigen>
#include <eigen3/Eigen/StdVector>
#include <iostream>
#include <cmath>
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "nav_msgs/Odometry.h"
#include "nav_msgs/Path.h"
#include "quadrotor_msgs/PositionCommand.h"
#include "sensor_msgs/Range.h"
#include "tf/transform_broadcaster.h"
#include "visualization_msgs/Marker.h"
#include "visualization_msgs/MarkerArray.h"
#include "uav_utils/tool_function.hpp"

double maxDist_;
double x_max_dis_gain_ = 0.7321;
double y_max_dis_gain_ = 0.6215;

double scale_;
Eigen::Matrix4d cam2Body;
std::string mesh_resource;
visualization_msgs::Marker robotModel;

std::vector<Eigen::Vector3d> fovNode;
visualization_msgs::Marker markerFovNode;
visualization_msgs::Marker markerFovEdge;
visualization_msgs::Marker cylinderMarker;

ros::Subscriber odomSub_;
ros::Publisher robotPub_, fovPub_, pathPub_, cylinderPub_;
tf::TransformBroadcaster* broadcaster;
geometry_msgs::PoseStamped poseROS_;
nav_msgs::Path pathROS_;

void initFOV() {
  double x_max_dis = maxDist_ * x_max_dis_gain_;
  double y_max_dis = maxDist_ * y_max_dis_gain_;

  fovNode.resize(5);
  fovNode[0] = Eigen::Vector3d(0, 0, 0);
  fovNode[1] = Eigen::Vector3d(x_max_dis, y_max_dis, maxDist_);
  fovNode[2] = Eigen::Vector3d(x_max_dis, -y_max_dis, maxDist_);
  fovNode[3] = Eigen::Vector3d(-x_max_dis, -y_max_dis, maxDist_);
  fovNode[4] = Eigen::Vector3d(-x_max_dis, y_max_dis, maxDist_);

  markerFovNode.header.frame_id = "world";
  markerFovNode.action = visualization_msgs::Marker::ADD;
  markerFovNode.type = visualization_msgs::Marker::SPHERE_LIST;
  markerFovNode.ns = "fovNode";
  markerFovNode.pose.orientation.w = 1;
  markerFovNode.scale.x = 0.05;
  markerFovNode.scale.y = 0.05;
  markerFovNode.scale.z = 0.05;
  markerFovNode.color.r = 0.0;
  markerFovNode.color.g = 1.0;
  markerFovNode.color.b = 0.0;
  markerFovNode.color.a = 1;

  markerFovEdge.header.frame_id = "world";
  markerFovEdge.action = visualization_msgs::Marker::ADD;
  markerFovEdge.type = visualization_msgs::Marker::LINE_LIST;
  markerFovEdge.ns = "fovEdge";
  markerFovEdge.pose.orientation.w = 1;
  markerFovEdge.scale.x = 0.05;
  markerFovEdge.color.r = 0.5f;
  markerFovEdge.color.g = 0.0;
  markerFovEdge.color.b = 0.0;
  markerFovEdge.color.a = 1;
}

void pubFOV(Eigen::Vector3d& p, Eigen::Quaterniond& q) {
  visualization_msgs::Marker clear_previous_msg;
  clear_previous_msg.action = visualization_msgs::Marker::DELETEALL;

  visualization_msgs::MarkerArray markerArray_fov;
  markerFovNode.points.clear();
  markerFovEdge.points.clear();

  markerFovNode.color.r = 0.0;
  markerFovNode.color.g = 0.0;
  markerFovNode.color.b = 1.0;
  markerFovNode.color.a = 1.0;

  markerFovEdge.color.r = 0.0;
  markerFovEdge.color.g = 0.0;
  markerFovEdge.color.b = 0.0;
  markerFovEdge.color.a = 0.4;
  markerFovEdge.scale.x = 0.06;

  Eigen::Matrix4d transBody2World = toolFunction::constructTransform(p, q);
  Eigen::Matrix4d transCam2World = transBody2World * cam2Body;

  std::vector<geometry_msgs::Point> fov_node_marker;
  for (int i = 0; i < (int)fovNode.size(); i++) {
    Eigen::Vector4d vector_temp_homo(fovNode[i].x(), fovNode[i].y(), fovNode[i].z(), 1.0);
    Eigen::Vector4d p_world_homogeneous = transCam2World * vector_temp_homo;
    Eigen::Vector3d vector_temp = p_world_homogeneous.head<3>();

    geometry_msgs::Point pt;
    pt.x = vector_temp[0];
    pt.y = vector_temp[1];
    pt.z = vector_temp[2];
    fov_node_marker.push_back(pt);
    markerFovNode.points.push_back(pt);
  }

  // 原点连向四个顶点
  for (int i = 1; i <= 4; ++i) {
    markerFovEdge.points.push_back(fov_node_marker[0]);
    markerFovEdge.points.push_back(fov_node_marker[i]);
  }

  // 添加外框边框线：顶点1-2，2-3，3-4，4-1
  for (int i = 1; i <= 4; ++i) {
    markerFovEdge.points.push_back(fov_node_marker[i]);
    markerFovEdge.points.push_back(fov_node_marker[i % 4 + 1]);
  }

  markerArray_fov.markers.push_back(clear_previous_msg);
  markerArray_fov.markers.push_back(markerFovNode);
  markerArray_fov.markers.push_back(markerFovEdge);
  fovPub_.publish(markerArray_fov);
}

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
  Eigen::Vector3d pos(msg->pose.pose.position.x,
                      msg->pose.pose.position.y,
                      msg->pose.pose.position.z);

  Eigen::Quaterniond quat(msg->pose.pose.orientation.w,
                          msg->pose.pose.orientation.x,
                          msg->pose.pose.orientation.y,
                          msg->pose.pose.orientation.z);

  pubFOV(pos, quat);

  Eigen::Vector3d ypr = toolFunction::quaternionToypr(quat);
  ypr(2) += M_PI;
  Eigen::Quaterniond newQuat = toolFunction::yprToquaternion(ypr);

  robotModel.header.frame_id = "world";
  robotModel.header.stamp = msg->header.stamp;
  robotModel.ns = "mesh";
  robotModel.id = 0;
  robotModel.type = visualization_msgs::Marker::MESH_RESOURCE;
  robotModel.action = visualization_msgs::Marker::ADD;
  robotModel.mesh_use_embedded_materials = true;
  robotModel.pose.position.x = pos(0) - 0.25;
  robotModel.pose.position.y = pos(1);
  robotModel.pose.position.z = pos(2);
  robotModel.pose.orientation.w = newQuat.w();
  robotModel.pose.orientation.x = newQuat.x();
  robotModel.pose.orientation.y = newQuat.y();
  robotModel.pose.orientation.z = newQuat.z();
  robotModel.scale.x = 0.002;
  robotModel.scale.y = 0.002;
  robotModel.scale.z = 0.002;
  robotModel.color.a = 0;
  robotModel.mesh_resource = mesh_resource;
  robotPub_.publish(robotModel);

  // ✅ 圆柱体上下对称显示
  cylinderMarker.header.frame_id = "world";
  cylinderMarker.header.stamp = msg->header.stamp;
  cylinderMarker.ns = "cylinder";
  cylinderMarker.id = 1;
  cylinderMarker.type = visualization_msgs::Marker::CYLINDER;
  cylinderMarker.action = visualization_msgs::Marker::ADD;
  cylinderMarker.pose.position.x = pos.x();
  cylinderMarker.pose.position.y = pos.y();
  cylinderMarker.pose.position.z = pos.z();  // 不偏移，中心即无人机中心
  cylinderMarker.pose.orientation.w = 1.0;
  cylinderMarker.scale.x = 1.1;
  cylinderMarker.scale.y = 1.1;
  cylinderMarker.scale.z = 0.4;  // 总高度 0.8，上下各 0.4
  cylinderMarker.color.r = 1.0;
  cylinderMarker.color.g = 0.0;
  cylinderMarker.color.b = 0.0;
  cylinderMarker.color.a = 0.4;
  cylinderPub_.publish(cylinderMarker);

  poseROS_.header = msg->header;
  poseROS_.header.frame_id = "world";
  poseROS_.pose = msg->pose.pose;
  static ros::Time prevt = msg->header.stamp;
  if ((msg->header.stamp - prevt).toSec() > 0.1) {
    prevt = msg->header.stamp;
    pathROS_.header = poseROS_.header;
    pathROS_.poses.push_back(poseROS_);
    pathPub_.publish(pathROS_);
  }

  // TF: body → camera
  Eigen::Vector3d t = cam2Body.block<3, 1>(0, 3);
  Eigen::Matrix3d R = cam2Body.block<3, 3>(0, 0);
  Eigen::Quaterniond q_cam(R);
  tf::Transform tf_cam2body;
  tf_cam2body.setOrigin(tf::Vector3(t.x(), t.y(), t.z()));
  tf_cam2body.setRotation(tf::Quaternion(q_cam.x(), q_cam.y(), q_cam.z(), q_cam.w()));
  broadcaster->sendTransform(tf::StampedTransform(tf_cam2body, msg->header.stamp, "body", "camera"));
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "odom_visualization");
  ros::NodeHandle nh("~");

  nh.param("/robot_scale", scale_, 0.2);
  nh.param("/common_use/sensing_range", maxDist_, 4.0);
  nh.param("/mesh_resource", mesh_resource, std::string("package://odom_visualization/meshes/real400.dae"));

  cam2Body << 0.0, 0.0, 1.0, 0.1,
              1.0, 0.0, 0.0, 0.0,
              0.0, 1.0, 0.0, 0.0,
              0.0, 0.0, 0.0, 1.0;

  odomSub_ = nh.subscribe("odom", 100, odomCallback);
  robotPub_ = nh.advertise<visualization_msgs::Marker>("DroneModel", 100, true);
  fovPub_ = nh.advertise<visualization_msgs::MarkerArray>("FovModel", 5);
  pathPub_ = nh.advertise<nav_msgs::Path>("path", 100, true);
  cylinderPub_ = nh.advertise<visualization_msgs::Marker>("cylinder_marker", 10);

  tf::TransformBroadcaster b;
  broadcaster = &b;
  initFOV();

  ros::spin();
  return 0;
}