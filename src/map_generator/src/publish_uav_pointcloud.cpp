#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <pcl/io/pcd_io.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/transforms.h>
#include <Eigen/Dense>

pcl::PointCloud<pcl::PointXYZ>::Ptr uav_model(new pcl::PointCloud<pcl::PointXYZ>());
ros::Publisher pc_pub;

bool loadPointCloud(const std::string& path) {
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(path, *uav_model) == -1) {
        ROS_ERROR("Couldn't read file: %s", path.c_str());
        return false;
    }
    ROS_INFO("Loaded UAV point cloud: %ld points", uav_model->size());
    return true;
}

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    
    transform(0, 3) = msg->pose.pose.position.x;
    transform(1, 3) = msg->pose.pose.position.y;
    transform(2, 3) = msg->pose.pose.position.z;

    Eigen::Quaternionf q(
        msg->pose.pose.orientation.w,
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z
    );
    Eigen::Matrix3f rot = q.toRotationMatrix();
    transform.block<3,3>(0,0) = rot;
    pcl::PointCloud<pcl::PointXYZ>::Ptr transformed(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::transformPointCloud(*uav_model, *transformed, transform);

    sensor_msgs::PointCloud2 cloud_msg;
    pcl::toROSMsg(*transformed, cloud_msg);
    cloud_msg.header.frame_id = "world";
    cloud_msg.header.stamp = msg->header.stamp;

    pc_pub.publish(cloud_msg);
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "uav_model_publisher");
    ros::NodeHandle nh("~");  

    std::string default_pcd_path = "/home/zqx/projects_tracking/gcopter/src/map_generator/config/real400_downsample.pcd";
    std::string pcd_path;
    nh.param<std::string>("pcd_path", pcd_path, default_pcd_path);

    if (!loadPointCloud(pcd_path)) {
        return -1;
    }

    pc_pub = nh.advertise<sensor_msgs::PointCloud2>("/uav_model_cloud", 1);
    ros::Subscriber odom_sub = nh.subscribe("/target/odom", 1, odomCallback);

    ros::spin();
    return 0;
}