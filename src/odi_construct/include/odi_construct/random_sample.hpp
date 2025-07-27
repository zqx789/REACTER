#ifndef RANDOM_SAMPLE_HPP
#define RANDOM_SAMPLE_HPP

#include <iostream>
#include <Eigen/Dense>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <geometry_msgs/Vector3.h>
#include <vector>
#include "poly_prediction/poly_prediction.h"
#include "uav_utils/raycaster.hpp"

namespace odi_construct
{

enum ObservationRegion 
{
    REGION_TRACING,
    REGION_LATERAL_L,
    REGION_LATERAL_R,
    REGION_PARALLEL_L,
    REGION_PARALLEL_R,
    REGION_TRACING_AND_LATERAL
};

struct RegionRange 
{
    double longi_min;
    double longi_max;
    double lati_min;
    double lati_max;
};

inline RegionRange getObservationRegion(const ObservationRegion& region) 
{   
    RegionRange range;    
    range.lati_min = 85.0;
    range.lati_max = 95.0;
    switch(region) 
    {
        case REGION_TRACING:      
            range.longi_min = 180 - 10;
            range.longi_max = 180 + 10;
            break;
        case REGION_LATERAL_L:    
            range.longi_min = 180 - 65;
            range.longi_max = 180 - 10;
            break;
        case REGION_LATERAL_R:    
            range.longi_min = 180 + 10;
            range.longi_max = 180 + 65;
            break;
        case REGION_PARALLEL_L:   
            range.longi_min = 180 - 90;
            range.longi_max = 180 - 65;
            break;
        case REGION_PARALLEL_R:   
            range.longi_min = 180 + 65;
            range.longi_max = 180 + 90;
            break;
        case REGION_TRACING_AND_LATERAL: 
            range.longi_min = 180 - 65;
            range.longi_max = 180 + 65;
            break;
    }
    
    return range;
}

class RandomSample
{
  private:
    Eigen::Vector3d center_;
    double radius_, height_;
    std::shared_ptr<plan_env::SDFMap> sdf_map_;      

  public:
    RandomSample() = default;
    inline RandomSample(const Eigen::Vector3d& center,
                        const double& radius,
                        const double& height)
                    : center_(center), radius_(radius), height_(height){}

    inline void setMap(const std::shared_ptr<plan_env::SDFMap>& map)
    {
        sdf_map_ = map;
    }
    inline double randomDouble(double min, double max) 
    {
        return min + (max - min) * ((double) rand() / RAND_MAX);
    }    

    inline Eigen::Vector3d samplePointInLocalSphereRing(double r_min, double r_max, 
                                                        double latitude_deg_min, 
                                                        double latitude_deg_max, 
                                                        double longitude_deg_min, 
                                                        double longitude_deg_max) 
    {
        
        double longitude_rad_min = longitude_deg_min * M_PI / 180.0;
        double longitude_rad_max = longitude_deg_max * M_PI / 180.0;
        double latitude_rad_min = latitude_deg_min * M_PI / 180.0;
        double latitude_rad_max = latitude_deg_max * M_PI / 180.0;
        double r = randomDouble(r_min, r_max);                             
        double theta = randomDouble(longitude_rad_min, longitude_rad_max); 
        double phi = randomDouble(latitude_rad_min, latitude_rad_max);     
        double x = r * sin(phi) * cos(theta);
        double y = r * sin(phi) * sin(theta);
        double z = r * cos(phi);

        return Eigen::Vector3d(x, y, z);
    }

    inline Eigen::Matrix3d generateRotationMatrix(double m, double n) 
    {
        Eigen::Vector3d direction(m, n, 0);
        direction.normalize();  
        Eigen::Vector3d x_axis(1, 0, 0);
        Eigen::Vector3d rotation_axis = x_axis.cross(direction);
        rotation_axis.normalize();  
        double angle = acos(x_axis.dot(direction));  
        Eigen::AngleAxisd angle_axis(angle, rotation_axis);
        Eigen::Matrix3d rotation_matrix = angle_axis.toRotationMatrix();
        return rotation_matrix;
    }

   inline bool samplePointInGlobalSphereRing1(const Eigen::Vector3d& center, 
                                             const Eigen::Vector3d& direction, 
                                             const std::pair<double ,double>& xi, 
                                             const double r_min, double r_max, 
                                             const int sampleNum,
                                             const std::pair<bool, int>& corner_flag,
                                             std::vector<Eigen::Vector3d>& sampledPoints)      
    {   
        ObservationRegion obregion_temp;
        deterObservRegion(xi, corner_flag, obregion_temp);
        sampledPoints.clear();
        sampledPoints.reserve(sampleNum);              
        RegionRange range = getObservationRegion(obregion_temp);
        
        double m,n;
        m = direction.x();
        n = direction.y();
        Eigen::Matrix3d rotation_matrix = generateRotationMatrix(m, n);
        sampledPoints.clear();
        
        double loopTime = 0;
        ros::Time loopStart = ros::Time::now(); 
        while (static_cast<int>(sampledPoints.size()) < sampleNum)
        {   
            loopTime = (ros::Time::now() - loopStart).toSec();
            if (loopTime > 0.1)
            {   
                ROS_INFO("Loop time out -- one sample");
                return false;
            }
        
            Eigen::Vector3d local_vec = samplePointInLocalSphereRing(r_min, r_max, range.lati_min, range.lati_max, range.longi_min, range.longi_max);
            Eigen::Vector3d global_vec = center + rotation_matrix * local_vec;               
            
            if (sdf_map_->getDistance(global_vec) <= 0.5)
            {
                continue;
            }

            if (sdf_map_ -> isInMap(global_vec) && !sdf_map_ -> isOccupied(global_vec) && checkLineValid(global_vec, center))
            {
                sampledPoints.push_back(global_vec);
            }
        }
        
        return true;        
    }

    inline void deterObservRegion(const std::pair<double ,double>& xi,     
                                  const std::pair<bool, int>& corner_flag, 
                                  ObservationRegion& region)               
    {
        double xi_left = xi.first;
        double xi_right = xi.second;

        if (corner_flag.first)
        {   
            if (corner_flag.second == 1)
            {
                region = ObservationRegion::REGION_PARALLEL_R;
                
            }
            else if (corner_flag.second == 2)
            {
                region = ObservationRegion::REGION_PARALLEL_L;
                
            }
            else
            {
                region = ObservationRegion::REGION_TRACING;
                
            }
        }
        else
        {
            if (xi_left == 0 && xi_right == 0)
            {
                region = ObservationRegion::REGION_TRACING_AND_LATERAL;
            }
            else if (xi_left != 0 && xi_right != 0)
            {
                region = ObservationRegion::REGION_TRACING;
            }
            else if (xi_left == 0 && xi_right != 0)
            {
                region = ObservationRegion::REGION_LATERAL_L;
            }
            else if (xi_left != 0 && xi_right == 0)
            {
                region = ObservationRegion::REGION_LATERAL_R;
            }
        }
    } 

   inline bool getTotalSample(const target_prediction::PredictionArray& predictArray,        
                              const std::vector<std::pair<double ,double>>& xiPairArray,     
                              const double r_min, double r_max,                              
                              const int sampleNum,                                           
                              std::pair<bool, int> corner_flag,                              
                              const Eigen::Vector3d bearing_vec,                             
                              std::vector<std::vector<Eigen::Vector3d>>& sampledViewpts)     
    {   
        sampledViewpts.clear();
        if (predictArray.PredArray.size() != xiPairArray.size())
        {
            ROS_INFO_THROTTLE(1.0, "Predicition size not equal with EC size, Please recheck");
            return false;
        }

        double loopTime = 0;
        ros::Time loopStart = ros::Time::now();
        for (size_t i = 0; i < predictArray.PredArray.size(); i++)
        {   
            loopTime = (ros::Time::now() - loopStart).toSec();
            if (loopTime > 0.3)
            {   
                ROS_INFO("Loop time out -- entire sample");
                return false;
            } 

            std::vector<Eigen::Vector3d> temp_sample;
            temp_sample.reserve(sampleNum);
            Eigen::Vector3d center(predictArray.PredArray[i].position.x, 
                                   predictArray.PredArray[i].position.y, 
                                   predictArray.PredArray[i].position.z);

            Eigen::Vector3d direction(predictArray.PredArray[i].velocity.x, 
                                      predictArray.PredArray[i].velocity.y, 
                                      predictArray.PredArray[i].velocity.z);

            if (direction.norm() < 0.1)
            {
                direction = bearing_vec;
            }

            double total_xi = xiPairArray[i].first + xiPairArray[i].second;
            total_xi = std::max(0.0, std::min(0.2, total_xi));
            double r_min_star = (1 - 2.0 * total_xi) * r_min;
            double r_max_star = (1 - 2.0 * total_xi) * r_max;

            bool sample_flag = samplePointInGlobalSphereRing1(center, 
                                                             direction, 
                                                             xiPairArray[i], 
                                                             r_min_star, 
                                                             r_max_star, 
                                                             sampleNum, 
                                                             corner_flag,
                                                             temp_sample);
            if (!sample_flag)
            { 
                ROS_WARN( "Sample one viewpts failed");
                return false;
            }
            sampledViewpts.push_back(temp_sample);
        }
        return true;
    }

    inline bool checkLineValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1, double max_dist = 100) 
    { 
        if (!sdf_map_ ->isInMap(p0) || !sdf_map_ ->isInMap(p1))
        {
            ROS_INFO_THROTTLE(1.0, "CheckLineValid function: Point not in map");
            return false;
        }
        
        if ((p0 - p1).norm() > max_dist)
        {   
            return false;
        }
        
        std::vector<Eigen::Vector3i> castedPointsIndex;
        raycast::RayCaster(sdf_map_ ->pos2idx(p0), sdf_map_ ->pos2idx(p1), castedPointsIndex);

        for (auto& pointIndex : castedPointsIndex)
        {   
            Eigen::Vector3d castedPoint = sdf_map_ -> idx2pos(pointIndex);
            if (sdf_map_ -> isOccupied(castedPoint))
            {
                return false;
            }
        }
        return true;
    }

};


}
#endif