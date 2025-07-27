#ifndef ENV_COMPLEXITY_HPP
#define ENV_COMPLEXITY_HPP

#include <iostream>
#include <Eigen/Dense>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <geometry_msgs/Vector3.h>
#include <vector>
#include "odi_construct/obscluster_finder.h"

namespace odi_construct
{

class EnvComplexityCal
{
  private:
    double heightCostant, 
           radiusThres;
    double omega_d,
           omega_gamma;

    ros::NodeHandle nh_; 

  public:
    EnvComplexityCal() = default;
    ~EnvComplexityCal()= default;   
    
    inline void init(const ros::NodeHandle& nh)
    {
        nh_ = nh;
        nh_.getParam("/odi_construct/RadiusThres", radiusThres);
        nh_.getParam("/odi_construct/HeightCostant", heightCostant);
        nh_.getParam("/odi_construct/Omega_gamma", omega_gamma);
        nh_.getParam("/odi_construct/Omega_d", omega_d);
    }

    inline bool isPredictIntersectObsCluster(const Eigen::Vector3d& center,  
                                             const double radius,            
                                             const double height,            
                                             const ObsCluster& obs,          
                                             double& nearestDistance)        
    {
        double nearestX = std::max(obs.box_min_.x(), std::min(center.x(), obs.box_max_.x()));
        double nearestY = std::max(obs.box_min_.y(), std::min(center.y(), obs.box_max_.y()));
        double dx = center.x() - nearestX;
        double dy = center.y() - nearestY;
        nearestDistance = std::sqrt(dx * dx + dy * dy);       
        bool xyIntersect = nearestDistance <=  radius;        

        double cylinderMinZ = center.z() - height;
        double cylinderMaxZ = center.z() + height;

        bool zIntersect = !(obs.box_max_.z() < cylinderMinZ || obs.box_min_.z() > cylinderMaxZ);
        return xyIntersect && zIntersect;
    }

    inline std::tuple<int, double, double> checkObsPosAndAngle(const Eigen::Vector3d& center,
                                                               const Eigen::Vector2d& v_fai,
                                                               const ObsCluster& obsclust)
    {
        Eigen::Vector2d p1(obsclust.box_min_.x(), obsclust.box_min_.y());
        Eigen::Vector2d p2(obsclust.box_max_.x(), obsclust.box_min_.y());
        Eigen::Vector2d p3(obsclust.box_max_.x(), obsclust.box_max_.y());
        Eigen::Vector2d p4(obsclust.box_min_.x(), obsclust.box_max_.y());

        std::vector<Eigen::Vector2d> rect_vertices = { p1, p2, p3, p4 };

        bool all_left = true;     
        bool all_right = true;    
        double min_angle = 180.0; 
        double max_angle = 0.0;   
        
        auto crossProduct = [](const Eigen::Vector2d& v_fai, const Eigen::Vector2d& v_p) {
            return v_fai.x() * v_p.y() - v_fai.y() * v_p.x();
        };

        auto calculateAngleWithVfai = [](const Eigen::Vector2d& v_fai, const Eigen::Vector2d& v_p) {
            double dot = v_fai.dot(v_p);               
            double norm_fai = v_fai.norm();            
            double norm_p = v_p.norm();                
            double angle = std::acos(dot / (norm_fai * norm_p)); 
            angle = angle * 180.0 / M_PI;              
            return angle;                              
        };

        for (const Eigen::Vector2d& p : rect_vertices) 
        {
            Eigen::Vector2d v_p = p - Eigen::Vector2d(center.x(), center.y());
            double cross = crossProduct(v_fai, v_p);

            if (cross > 0) {
                all_right = false;  
            } else if (cross < 0) {
                all_left = false;   
            }

            double angle = calculateAngleWithVfai(v_fai, v_p);
            min_angle = std::min(min_angle, std::fabs(angle));
            max_angle = std::max(max_angle, std::fabs(angle));
        }

        int position_result;

        if (all_left) {
            position_result = 1; 
        } else if (all_right) {
            position_result = 2; 
        } else {
            if (std::fabs(min_angle) < 90 && std::fabs(max_angle) < 90)
            {
                min_angle = 0;
            }
            
            if (std::fabs(min_angle) > 90 && std::fabs(max_angle) > 90)
            {
                max_angle = 180;
            }

            position_result = 0; 
        }

        return std::make_tuple(position_result, min_angle, max_angle);
    }
    
    inline void calEnvComplexity(const std::list<ObsCluster>& obsclusters, 
                                 const target_prediction::PredictionArray& predictArray,
                                 std::vector<std::pair<double ,double>>& xiArray)
    {   
        int size = predictArray.PredArray.size();
        for (int i = 0; i < size; i++)
        {
            Eigen::Vector3d predPos;
            double velDirection;
            double xi_l = 0, xi_r = 0;

            predPos.x() = predictArray.PredArray[i].position.x;
            predPos.y() = predictArray.PredArray[i].position.y;
            predPos.z() = predictArray.PredArray[i].position.z;
            
            Eigen::Vector2d v_direction(predictArray.PredArray[i].velocity.x, 
                                        predictArray.PredArray[i].velocity.y); 
            int obsNum = 0, obsNum_l = 0, obsNum_r = 0;
            double k = 0.8;            
            double x0 = 5.0;
            std::function<double(double)> sigmoid = [k, x0](double x) {
                return 0.4 / (1.0 + std::exp(-k * (x - x0))) + 0.6;
            };

            for (auto obs : obsclusters)
            {   
                double nearestDist;
                bool isIntersect = isPredictIntersectObsCluster(predPos, radiusThres, heightCostant, obs, nearestDist);
                if (!isIntersect)
                {
                    continue;        
                }
                
                std::tuple<int, double, double> tem_tuple;
                tem_tuple = checkObsPosAndAngle(predPos, v_direction, obs);
                double delta_angle = std::fabs(std::get<2>(tem_tuple) - std::get<1>(tem_tuple));
                double obs_min_angle = std::get<1>(tem_tuple);

                double temp_rho  = 1 -  obs_min_angle / 180;           
                double temp_d    = 1 - nearestDist / radiusThres;      
                double temp_gmma = delta_angle / 360;                  
                double temp_xi = temp_rho * (omega_d * temp_d + omega_gamma * temp_gmma);
                
                int index = std::fabs(std::get<0>(tem_tuple));
                
                (index == 1) ? (xi_l += temp_xi, obsNum_l++) : (index == 2) ? (xi_r += temp_xi, obsNum_r++) : (xi_l += temp_xi, xi_r += temp_xi, obsNum_r++, obsNum_l++, obsNum++);
            }

            xi_r = (obsNum_r == 0) ? 0 : xi_r * sigmoid(obsNum) / obsNum_r;
            xi_l = (obsNum_l == 0) ? 0 : xi_l * sigmoid(obsNum) / obsNum_l;
            
            xiArray.push_back(make_pair(xi_l, xi_r));
        }    
}

};

}
#endif