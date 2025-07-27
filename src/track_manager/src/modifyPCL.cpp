#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cmath>  

ros::Publisher pointcloud_pub;

void pointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
{
    
    double target_resolution = 0.03;

    
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*cloud_msg, *cloud);

    
    pcl::PointCloud<pcl::PointXYZ>::Ptr dense_cloud(new pcl::PointCloud<pcl::PointXYZ>());

    
    for (size_t i = 0; i < cloud->points.size() - 1; ++i)
    {
        pcl::PointXYZ p1 = cloud->points[i];
        pcl::PointXYZ p2 = cloud->points[i + 1];

        
        dense_cloud->points.push_back(p1);

        
        double dx = p2.x - p1.x;
        double dy = p2.y - p1.y;
        double dz = p2.z - p1.z;
        double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

        
        int num_points_to_insert = std::ceil(distance / target_resolution);

        
        for (int j = 1; j <= num_points_to_insert; ++j)
        {
            double ratio = j / static_cast<double>(num_points_to_insert);
            pcl::PointXYZ new_point;
            new_point.x = p1.x + ratio * dx;
            new_point.y = p1.y + ratio * dy;
            new_point.z = p1.z + ratio * dz;
            dense_cloud->points.push_back(new_point);
        }
    }

    
    dense_cloud->points.push_back(cloud->points.back());

    
    dense_cloud->width = dense_cloud->points.size();
    dense_cloud->height = 1;  
    dense_cloud->is_dense = true;

    
    sensor_msgs::PointCloud2 dense_cloud_msg;
    pcl::toROSMsg(*dense_cloud, dense_cloud_msg);
    dense_cloud_msg.header = cloud_msg->header;  

    
    pointcloud_pub.publish(dense_cloud_msg);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "pointcloud_densification_node");
    ros::NodeHandle nh;

    
    ros::Subscriber pointcloud_sub = nh.subscribe("/manual_global_cloud", 1, pointCloudCallback);
    pointcloud_pub = nh.advertise<sensor_msgs::PointCloud2>("/dense_pointcloud", 1);

    ros::spin();
    return 0;
}
