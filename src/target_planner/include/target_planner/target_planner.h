#ifndef _TARGET_PLANNER_H_
#define _TARGET_PLANNER_H_

#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>
#include <random>
#include <signal.h>
#include <termios.h>
#include <unistd.h>

#include <Eigen/Dense>
#include <geometry_msgs/PoseStamped.h>

#include <ros/ros.h>
#include "gcopter/trajectory.hpp"
#include "gcopter/minco.hpp"
#include "gcopter/lbfgs.hpp"
#include "gcopter/visualization.hpp"

#include <quadrotor_msgs/PolyTraj.h>

using namespace std;
using namespace ros;
using namespace Eigen;

namespace target_planner {

class TargetPlanner {
private:
    bool waypts_input_completed_;
    double max_vel,     
           max_acc;
    int traj_id_;

    Eigen::VectorXd ts;                
    Eigen::Matrix3d iS, fS;            
    Eigen::MatrixXd waypoints;         
    std::vector<Eigen::Vector3d> display_input_waypts;   
    Trajectory<5> minJerkTraj;         

    std::shared_ptr<visualization::Visualization> visPtr_;
    std::shared_ptr<minco::MINCO_S3NU> jerkOpt_;

    ros::NodeHandle nh_;
    ros::Subscriber input_waypts_sub_;
    ros::Publisher  traj_pub_;
    ros::Timer      cmd_timer_;
    ros::Time       traj_generate_finished_;

public:
    TargetPlanner(/* args */) {}
    ~TargetPlanner() {}
    
    void init(ros::NodeHandle& nh);
    void setParams(ros::NodeHandle& nh);
    void inputWayptsCallback(const nav_msgs::Path::ConstPtr& msg);
    void cmdCallback(const ros::TimerEvent& e);
    std::vector<Eigen::Vector3d> convertMatrixToVector(const Eigen::MatrixXd &waypts);
    Eigen::VectorXd allocateTime(const Eigen::MatrixXd &wayPs, double vel, double acc);
    void JerkOptimize();
    void pub_traj(const Trajectory<5>& traj, const double& yaw, const ros::Time& stamp);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
 };
}  

#endif