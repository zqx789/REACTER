#include "misc/visualizer.hpp"
#include "gcopter/trajectory.hpp"
#include "gcopter/gcopter.hpp"
#include "gcopter/firi.hpp"
#include "gcopter/flatness.hpp"
#include "gcopter/voxel_map.hpp"
#include "gcopter/sfc_gen.hpp"
#include "gcopter/voxel_map.hpp"
#include "gcopter/prediction.hpp"
#include "gcopter/visualization.hpp"
#include "gcopter/bezier_prediction.hpp"

#include <ros/ros.h>
#include <ros/package.h>
#include <ros/console.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/PointCloud2.h>

#include <cmath>
#include <iostream>
#include <string>
#include <vector>
#include <memory>
#include <chrono>
#include <random>

bool mapInitialized = false;
voxel_map::VoxelMap voxelMap;

void mapCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
        if (!mapInitialized)
        {
            size_t cur = 0;
            const size_t total = msg->data.size() / msg->point_step;
            float *fdata = (float *)(&msg->data[0]);
            for (size_t i = 0; i < total; i++)
            {
                cur = msg->point_step / sizeof(float) * i;

                if (std::isnan(fdata[cur + 0]) || std::isinf(fdata[cur + 0]) ||
                    std::isnan(fdata[cur + 1]) || std::isinf(fdata[cur + 1]) ||
                    std::isnan(fdata[cur + 2]) || std::isinf(fdata[cur + 2]))
                {
                    continue;
                }
                voxelMap.setOccupied(Eigen::Vector3d(fdata[cur + 0],
                                                     fdata[cur + 1],
                                                     fdata[cur + 2]));
            }
            voxelMap.dilate(std::ceil(0 / voxelMap.getScale()));
            mapInitialized = true;
        }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "test_gco");
    ros::NodeHandle nh_;

    std::shared_ptr<prediction::Predict> prePtr_;
    std::shared_ptr<visualization::Visualization> visPtr_;

    prePtr_ = std::make_shared<prediction::Predict>(nh_);
    visPtr_ = std::make_shared<visualization::Visualization>(nh_);

    Eigen::Vector3i xyz(200,200,20);
    Eigen::Vector3d offset(-25,-25,0);
    double resolution = 0.25;
    voxelMap = voxel_map::VoxelMap(xyz, offset, resolution);
    prePtr_->setMap(voxelMap);

    ros::Subscriber mapSub = nh_.subscribe<sensor_msgs::PointCloud2>("/voxel_map", 10, mapCallBack);
    ros::Time start_time = ros::Time::now();
    std::vector<Eigen::Vector3d> pos;
    for (double t = 0; t <= 1; t += 0.1) { 
        double x = t;
        double y = std::pow(t, 3);
        pos.emplace_back(x, y, 0.0); 
    }

    Eigen::VectorXd initial_params(27);  
    for (int i = 0; i < 9; ++i) {
        initial_params[3 * i] = pos[i].x();
        initial_params[3 * i + 1] = pos[i].y();
        initial_params[3 * i + 2] = pos[i].z();
    }
    
    bezier_prediction::BezierFittingFunctor functor(pos);
    Eigen::LevenbergMarquardt<bezier_prediction::BezierFittingFunctor> lm(functor);

    Eigen::VectorXd params = initial_params;
    lm.minimize(params);

    std::vector<Eigen::Vector3d> optimized_control_points(10);
    for (int i = 0; i < 9; ++i) {
        optimized_control_points[i] = Eigen::Vector3d(params[3 * i], params[3 * i + 1], params[3 * i + 2]);
    }
    optimized_control_points[9] = pos.back();  
    bezier_prediction::NinthOrderBezierCurve optimized_curve(optimized_control_points)
    
    std::vector<Eigen::Vector3d> target_predcit;
    double start_t = 1.0;  
    double time_step = 0.1; 
    for (int i = 0; i < 10; ++i) {
        double t = start_t + i * time_step;
        std::cout << "t is"<< t << std::endl;
        Eigen::Vector3d predicted_point = optimized_curve.evaluate(t);
        target_predcit.push_back(predicted_point);
    }

    ros::Time end_time = ros::Time::now();
    double execution_time = (start_time - end_time).toSec() * 1000.0; 

    std::cout << "execution_time" << execution_time << std::endl;

    ros::Rate lr(10);

    while (ros::ok())
    {
        visPtr_->visualize_point_vector(pos, "past_observation", visualization::red);                                   
        visPtr_->visualize_point_vector(target_predcit, "target_predcit", visualization::green); 
        ros::spinOnce();
        lr.sleep();
    }

    return 0;
}
