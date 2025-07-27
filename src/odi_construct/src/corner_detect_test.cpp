#include <iostream>
#include <list>
#include <Eigen/Dense>
#include <utility>  

struct ObsCluster {
    Eigen::Vector3d box_min_;  
    Eigen::Vector3d box_max_;  
};

std::pair<bool, int> checkBoxRelVel(const std::list<ObsCluster>& corner_obscluster_, 
                                    const Eigen::Vector3d& direction,
                                    const Eigen::Vector3d& point) 
{
    bool all_left = true, all_right = true;
    std::cout << "direction vector is" << direction << std::endl;
    std::cout << "reference point is " << point << std::endl;

    
    for (const auto& obs : corner_obscluster_) 
    {   
        std::cout << "obs box_min is" << obs.box_min_ << std::endl;
        std::cout << "obs box_max is" << obs.box_max_ << std::endl;

        Eigen::Vector3d corners[8] = 
        {
            obs.box_min_,
            {obs.box_min_.x(), obs.box_min_.y(), obs.box_max_.z()},
            {obs.box_min_.x(), obs.box_max_.y(), obs.box_min_.z()},
            {obs.box_min_.x(), obs.box_max_.y(), obs.box_max_.z()},
            {obs.box_max_.x(), obs.box_min_.y(), obs.box_min_.z()},
            {obs.box_max_.x(), obs.box_min_.y(), obs.box_max_.z()},
            {obs.box_max_.x(), obs.box_max_.y(), obs.box_min_.z()},
            obs.box_max_
        };

        bool left = false, right = false;
        for (const auto& corner : corners) {

            Eigen::Vector3d relative_corner = corner - point;

            double cross_product_z = direction.cross(relative_corner).z();
            if (cross_product_z > 0) left = true;
            else right = true;

            if (left && right) return {true, 0};
        }

        if (right) all_left = false;
        if (left) all_right = false;
        if (!all_left && !all_right) return {true, 0};
    }

    if (all_left) return {true, 1};
    if (all_right) return {true, 2};
    return {true, 0};
}

int main(int argc, char** argv)
{
    Eigen::Vector3d cur_target_vel_(-0.508137, 0.522205, 0.0);  
    std::list<ObsCluster> corner_obscluster_;
    corner_obscluster_.push_back({Eigen::Vector3d(2, 2, 0), Eigen::Vector3d(10, 10, 6)});
    std::pair<bool, int> result1 = checkBoxRelVel(corner_obscluster_, cur_target_vel_, Eigen::Vector3d(50, 50, 0));
    std::cout << "Test 1: " << result1.first << ", " << result1.second << std::endl;

    return 0;
}
