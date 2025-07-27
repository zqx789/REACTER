#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>

ros::Publisher combined_pub;

pcl::PointCloud<pcl::PointXYZ>::Ptr static_cloud(new pcl::PointCloud<pcl::PointXYZ>());
pcl::PointCloud<pcl::PointXYZ>::Ptr uav_cloud(new pcl::PointCloud<pcl::PointXYZ>());

bool has_static = false;
bool has_uav = false;

void staticCallback(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::fromROSMsg(*msg, *static_cloud);
    has_static = true;
    if (has_uav) {
        pcl::PointCloud<pcl::PointXYZ> combined = *static_cloud + *uav_cloud;
        sensor_msgs::PointCloud2 out_msg;
        pcl::toROSMsg(combined, out_msg);
        out_msg.header = msg->header; 
        combined_pub.publish(out_msg);
    }
}

void uavCallback(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::fromROSMsg(*msg, *uav_cloud);
    has_uav = true;
    if (has_static) {
        pcl::PointCloud<pcl::PointXYZ> combined = *static_cloud + *uav_cloud;
        sensor_msgs::PointCloud2 out_msg;
        pcl::toROSMsg(combined, out_msg);
        out_msg.header = msg->header; 
        combined_pub.publish(out_msg);
    }
}

int main(int argc, char** argv) 
{
    ros::init(argc, argv, "map_merger");
    ros::NodeHandle nh;

    ros::Subscriber static_sub = nh.subscribe("/mock_map", 1, staticCallback);
    ros::Subscriber uav_sub = nh.subscribe("/uav_model_cloud", 1, uavCallback);

    combined_pub = nh.advertise<sensor_msgs::PointCloud2>("/manual_global_cloud", 1);

    ros::spin();
    return 0;
}