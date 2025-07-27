#ifndef _POLY_PREDICTION_H_
#define _POLY_PREDICTION_H_

#include <iostream>
#include <vector>
#include <Eigen/Eigen>
#include <Eigen/Dense>
#include <Eigen/QR> 
#include <atomic>
#include <cstddef>  
#include <atomic>
#include <algorithm>

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <std_msgs/Empty.h>

#include <target_prediction/Prediction.h>
#include <target_prediction/PredictionArray.h>
#include "uav_utils/visualizer.hpp"

namespace poly_prediction
{

class polyPredict 
{
private:
    
    int order_; 
    int maxPastObserNum,
        maxFurtPredicNum,
        sampleInterval;
    double distConstraint;
    
    int pubnum_;                
    Eigen::MatrixXd coeffs_;    
    double history_time_init_;  
    double target_speed_ = 0.0; 
    bool pastObserveReceived_;

    ros::NodeHandle nh_;
    ros::Timer visTimer_;
    ros::Subscriber detectSub_;   
    ros::Publisher futurePredictPub_;
    ros::Time last_sample_time, triger_time_;

    std::atomic_flag prediction_lock_ = ATOMIC_FLAG_INIT;
    std::atomic_flag target_obser_lock_ = ATOMIC_FLAG_INIT;
    
    std::vector<Eigen::Vector4d> past_observation_;              
    std::vector<Eigen::Vector3d> observation_pts_;               

    target_prediction::PredictionArray future_prediction_;       
    std::vector<Eigen::Vector3d> prediction_pts_;                
    std::shared_ptr<visualizer::Visualizer> visPtr_;   

public:
    
    polyPredict(){}
    ~polyPredict(){}

    void init(ros::NodeHandle& nh);
    Eigen::Vector3d evaluatePos(double t);
    Eigen::Vector3d evaluateVel(double t); 
    void detectTargetCallback(const nav_msgs::Odometry& target_state);
    void getTargetWeight(std::vector<Eigen::Vector4d>& past_observation_,            
                         std::vector<Eigen::Vector4d>& target_relative_time_obser,   
                         std::vector<double>& history_weight_list);                   
    void fitCurve(const std::vector<Eigen::Vector4d>& observations, const std::vector<double>& weights);
   
    void visCallback(const ros::TimerEvent& e);
    void getFuturePredict(const std::vector<Eigen::Vector4d>& past_obser,    
                          const int& replanTimeHorizon,                      
                          target_prediction::PredictionArray& predictMsg);   
    bool conductPrediction(const int& replanTimeHorizon,
                           target_prediction::PredictionArray& predictMsg);

    bool pointValidCheck(const std::vector<Eigen::Vector3d>& points, 
                                  const double& constrainDist);

    void predArrayToPts(const target_prediction::PredictionArray& future_prediction,    
                        std::vector<Eigen::Vector3d>& prediction_pts);
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}
#endif