#include "track_manager/track_manager.h"

namespace track_manager
{

void trackManager::init(ros::NodeHandle& nh)
{   
    nh_ = nh;                                         
    getParams(nh_);

    traj_id_ = 0;
    visLineTracing_.clear();
    visLineLateral_.clear();
    visLineParallel_.clear();
    visOcclusion_.clear();

    cur_drone_pos_.setZero();
    last_drone_pos_.setZero();
    hover_state_.setZero();
    replanPoints_.clear();
    xiPairMsg_.clear();
    first_plan_ = true;
    emergency_flag_ = false;
    

    frontEndPts_.clear();
    frontEndPts_.clear();
    predictMsg_.PredArray.clear();
    predictPts_.clear();

    odom_received_ = target_odom_received_ = hover_flag_ = false;
    init_time_ = ros::Time::now();
    last_replan_ = ros::Time::now();
    planner_status_ = PlannerStatus::INITIALIZATION;

    pathSearcher_.reset(new path_planning::PathSearcher);
    pathSearcher_ -> init(nh_);
    sdf_map_ = pathSearcher_ -> getMap();

    trajOptimizer_.reset(new traj_optimize::TrajOptimizer);
    trajOptimizer_ -> init(nh_, sdf_map_);

    analyzerPtr_.reset(new analyzer::Analyzer(nh_, sdf_map_));

    visPtr_  = std::make_shared<visualizer::Visualizer>(nh_);
    
    odomSub_ = nh_.subscribe("/odom", 50, &trackManager::odomCallbck, this, ros::TransportHints().tcpNoDelay());
    targetOdomSub_ = nh_.subscribe("/target/odom", 50, &trackManager::targetOdomCallbck, this, ros::TransportHints().tcpNoDelay());  
    pointCloudSub_ = nh_.subscribe("global_cloud", 5, &trackManager::pointCloudCallback, this, ros::TransportHints().tcpNoDelay());  

    cmdTimer_ = nh_.createTimer(ros::Duration(0.1), &trackManager::cmdCallback, this);
    visualizeTimer_ = nh_.createTimer(ros::Duration(0.1), &trackManager::visualCallback, this);
    trackManagTimer_ = nh_.createTimer(ros::Duration(0.01), &trackManager::trackManagCallback, this);

    traj_pub_ = nh_.advertise<quadrotor_msgs::PolyTraj>("poly_trajectory", 1);
    trackDistPub_ = nh_.advertise<std_msgs::Float64>("/tracking_dist", 1000);
    local_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/local_cloud", 1);
}

void trackManager::getParams(ros::NodeHandle& nh)
{
    
    nh.getParam("/track_manager/ReplanFreq", replanFreq);
    nh.getParam("/track_manager/ReplanTimeHorizon", replanTimeHorizon); 
    nh.getParam("/track_manager/ReplanThresDist", replanThresDist);
    nh.getParam("/track_manager/DisplayDist", displayDist);
    nh.getParam("/track_manager/Radius", radius);
}

void trackManager::visualCallback(const ros::TimerEvent& e)
{
    visPtr_ ->visualizeTraj(planned_traj_, "planned_traj");
    visPtr_ ->visualizeBall(Eigen::Vector3d(-10.0, 0.0, 1.2));
    visPtr_ ->visualizeBalls(replanPoints_, 0.05, visualizer::BLUE, "replanPoints");
    visPtr_ ->visualizeArrows(visLineTracing_, visualizer::YELLOW, 0.7, "visLineTracing");
    visPtr_ ->visualizeArrows(visLineLateral_, visualizer::GREEN, 0.5, "visLineLateral");
    visPtr_ ->visualizeArrows(visLineParallel_, visualizer::ORANGE, 0.6, "visLineParallel");
    visPtr_ ->visualizeArrows(visOcclusion_, visualizer::RED, 1.0, "visOcclusion");
}

void trackManager::cmdCallback(const ros::TimerEvent& e)
{   
    
    Eigen::Vector3d temp_bearing = cur_drone_pos_ - last_drone_pos_;

    if (temp_bearing.norm() > 0.05)
    {
        
        std::vector<Eigen::Vector3i> castedPointsIndex;
        raycast::RayCaster(sdf_map_ ->pos2idx(cur_drone_pos_), sdf_map_ ->pos2idx(cur_target_pos_), castedPointsIndex);
        for (auto& pointIndex : castedPointsIndex)
        {   
            Eigen::Vector3d castedPoint = sdf_map_ -> idx2pos(pointIndex);
            if (sdf_map_ -> isOccupied(castedPoint))
            {   
                visOcclusion_.emplace_back(cur_drone_pos_, cur_target_pos_);
            }
        }
    }

    if (temp_bearing.norm() > displayDist)
    {   
        
        Eigen::Vector3d bearing_vec = cur_target_pos_ - cur_drone_pos_;
        Eigen::Vector2d bearing_proj(bearing_vec.x(), bearing_vec.y());

        Eigen::Vector2d vel_proj(cur_target_vel_.x(), cur_target_vel_.y());

        
        double cos_theta = bearing_proj.dot(vel_proj) / (bearing_proj.norm() * vel_proj.norm());
        
        
        double angle_radians = std::acos(cos_theta);
        double angle_degrees = angle_radians * 180.0 / M_PI;

        if (angle_degrees >= 0 && angle_degrees < 10.0)
        {
            visLineTracing_.emplace_back(cur_drone_pos_, cur_target_pos_);
            last_drone_pos_ = cur_drone_pos_;
        }
        else if (angle_degrees >= 10.0 && angle_degrees < 60.0)
        {
            visLineLateral_.emplace_back(cur_drone_pos_, cur_target_pos_);
            last_drone_pos_ = cur_drone_pos_;
        }
        else
        {
            visLineParallel_.emplace_back(cur_drone_pos_, cur_target_pos_);
            last_drone_pos_ = cur_drone_pos_;
        } 
    }

    double tracking_dist = (cur_drone_pos_ - cur_target_pos_).norm();
    
    std_msgs::Float64 msg;
    msg.data = tracking_dist;
    trackDistPub_.publish(msg);
}

void trackManager::trackManagCallback(const ros::TimerEvent& e)
{   
    std::string cur_status = plannerStatusToString(planner_status_);
    ROS_INFO_THROTTLE(1.0, "Current PlannerStatus is : %s", cur_status.c_str());

    switch (planner_status_)
    {
        case INITIALIZATION:
        {   
            
            if (!odom_received_ || !target_odom_received_)
            {
                ROS_WARN_THROTTLE(1.0, "Odom or target odom not received, please check");
                return;
            }
            
            if (cur_target_vel_.norm() < 0.2)
            {   
                ROS_WARN_THROTTLE(1.0, "Wait the target to move");
                return;
            }

            
            changePlannerStatus(REPLANNING);
            break; 
        }

        case REPLANNING:
        {   
            static int count = 0;
            ROS_INFO_STREAM("---------------- Replanning iteration " << count << " ----------------");
            static ros::Time start_stamp = ros::Time::now();
            double timeFromStart = (ros::Time::now() - start_stamp).toSec();
            if (timeFromStart > 6.0 && cur_target_vel_.norm() < 0.1)
            {
                changePlannerStatus(EMERGENCY);
                return;
            }
            
            if (emergency_flag_)
            {
                changePlannerStatus(EMERGENCY);
                return;
            }

            ros::Time t_start = ros::Time::now();
            cur_replan_ = ros::Time::now() + ros::Duration(0.01);      
            double time_elapse = (cur_replan_ - last_replan_).toSec();

            Eigen::Vector3d drone_pos = cur_drone_pos_;
            Eigen::Vector3d drone_vel = cur_drone_vel_;
            Eigen::MatrixXd startPVA;
            startPVA.resize(3,3);

            if (first_plan_ || time_elapse > planned_traj_.getTotalDuration())
            {
                if (first_plan_)
                {
                    first_plan_ = false;
                }
                startPVA.col(0) = drone_pos;
                startPVA.col(1) = drone_vel;
                startPVA.col(2) = Eigen::Vector3d(0.0, 0.0, 0.0);              
            } else
            {
                startPVA.col(0) = planned_traj_.getPos(time_elapse);
                startPVA.col(1) = planned_traj_.getVel(time_elapse);
                startPVA.col(2) = planned_traj_.getAcc(time_elapse);
            }            



            
            ros::Time t_start_1 = ros::Time::now();
            bool plan_flag = pathSearcher_ -> conductPlanning(startPVA.col(0), 
                                                              0, 
                                                              frontEndMsg_,        
                                                              predictMsg_,         
                                                              xiPairMsg_);
            double time_front_path = (ros::Time::now() - t_start_1).toSec() * 1000.0;
            ROS_INFO_STREAM("Total path searching time: " << time_front_path << " ms");
            
            if (!plan_flag)                                                        
            {   
                std::cout << "Failed Reason: conductPlanning" << std::endl;
                ROS_WARN_THROTTLE(1.0, "FIRST_PLAN path searching failed");
                changePlannerStatus(REPLANNING);
                return;
            }
            replanPoints_.push_back(cur_drone_pos_);
            pathSearcher_ -> frontEndMsgToPts(frontEndMsg_, frontEndPts_);   
            pathSearcher_ -> predArrayToPts(predictMsg_, predictPts_);

            
            bool optmize_flag = trajOptimizer_ -> runOptimization(frontEndMsg_, 
                                                                  startPVA,
                                                                  predictMsg_,
                                                                  xiPairMsg_);
            if (!optmize_flag)            
            {   
                std::cout << "Failed Reason: runOptimization" << std::endl;
                ROS_WARN_THROTTLE(1.0, "FIRST_PLAN optimization failed");
                changePlannerStatus(REPLANNING);
                return;
            }

            planning_traj_ = trajOptimizer_ -> getOptTraj();
            bool trajValid = trajOptimizer_ -> trajColliCheck(planning_traj_, cur_replan_, 2.0); 
            
            
            count ++;
            
            if (trajValid)
            {
                emergency_flag_ = false;
                ROS_INFO("Replan Success");
                Eigen::Vector3d bearing_vector =  cur_target_pos_ - cur_drone_pos_;                      
                double yaw = std::atan2(bearing_vector.y(), bearing_vector.x());
                pubPolyTraj(planning_traj_, yaw, cur_replan_);
                
                last_replan_ = cur_replan_;
                planned_traj_ = planning_traj_;
                ros::Time t_end = ros::Time::now();
                double t = (t_end - t_start).toSec() * 1000;
                ROS_INFO_THROTTLE(1.0, "Optimize time is: %f", t);
            }

            else if (!trajOptimizer_ -> trajColliCheck(planned_traj_, last_replan_, 1.0))
            {   
                emergency_flag_ = true;
                ROS_INFO("Traj invalid");
            }
            
            else
            {   
                ROS_INFO("Replan failed, execute last traj");
            }
            double plan_time = (ros::Time::now() - t_start).toSec();
            
            break;
        }

        case EMERGENCY:
        {
            
            if (!hover_flag_)
            {
                hover_state_ = cur_drone_pos_;
                hover_flag_ = true;
            }
            ROS_INFO_THROTTLE(1.0, "HOVERING~~~~~~~~~");
            pubHoveringState(hover_state_, ros::Time::now());
            break;
        }
    }
} 

void trackManager::odomCallbck(const nav_msgs::Odometry& msg) 
{   
    if (!odom_received_)
    {
      odom_received_ = true;   
    }

    odom_ = msg;
    cur_drone_pos_.x() = odom_.pose.pose.position.x;
    cur_drone_pos_.y() = odom_.pose.pose.position.y;
    cur_drone_pos_.z() = odom_.pose.pose.position.z;

    cur_drone_vel_.x() = odom_.twist.twist.linear.x;
    cur_drone_vel_.y() = odom_.twist.twist.linear.y;
    cur_drone_vel_.z() = odom_.twist.twist.linear.z;
}

void trackManager::targetOdomCallbck(const nav_msgs::Odometry &msg)
{   
    if (!target_odom_received_)
    {
      target_odom_received_ = true;   
    }
    target_odom_ = msg;
    cur_target_pos_.x() = target_odom_.pose.pose.position.x;
    cur_target_pos_.y() = target_odom_.pose.pose.position.y;
    cur_target_pos_.z() = target_odom_.pose.pose.position.z;

    cur_target_vel_.x() = target_odom_.twist.twist.linear.x;
    cur_target_vel_.y() = target_odom_.twist.twist.linear.y;
    cur_target_vel_.z() = target_odom_.twist.twist.linear.z;
}

void trackManager::pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg) 
{   
    local_cloud_.clear();
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*cloud_msg, *cloud);
    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    kdtree.setInputCloud(cloud);
    
    pcl::PointXYZ searchPoint;
    searchPoint.x = cur_drone_pos_.x();
    searchPoint.y = cur_drone_pos_.y();
    searchPoint.z = cur_drone_pos_.z();
    
    std::vector<int> pointIdxRadiusSearch;
    std::vector<float> pointRadiusSquaredDistance;
    
    pcl::PointCloud<pcl::PointXYZ> localMap;
    if (kdtree.radiusSearch(searchPoint, radius, pointIdxRadiusSearch, pointRadiusSquaredDistance) > 0) 
    {
        for (size_t i = 0; i < pointIdxRadiusSearch.size(); ++i) 
        {
            localMap.points.push_back(cloud->points[pointIdxRadiusSearch[i]]);
            local_cloud_.push_back(Eigen::Vector3d(cloud->points[pointIdxRadiusSearch[i]].x,
                                                   cloud->points[pointIdxRadiusSearch[i]].y,
                                                   cloud->points[pointIdxRadiusSearch[i]].z));
        }
    }
    
    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(localMap, output);
    output.header.frame_id = "world";
    output.header.stamp = ros::Time::now();
    local_cloud_pub_.publish(output);
}

void trackManager::pubHoveringState(const Eigen::Vector3d& hover_p, const ros::Time& stamp) 
{
    quadrotor_msgs::PolyTraj traj_msg;
    traj_msg.hover = true;
    traj_msg.hover_p.resize(3);
    for (int i = 0; i < 3; ++i) {
        traj_msg.hover_p[i] = hover_p[i];
    }
    traj_msg.start_time = stamp;
    traj_msg.traj_id = traj_id_++;
    traj_pub_.publish(traj_msg);
}

void trackManager::pubPolyTraj(const Trajectory<5>& traj, 
                               const double& yaw, 
                               const ros::Time& stamp)
{   
    quadrotor_msgs::PolyTraj traj_msg;
    traj_msg.hover = false;
    traj_msg.order = 5;
    Eigen::VectorXd durs = traj.getDurations();
    int piece_num = traj.getPieceNum();
    traj_msg.duration.resize(piece_num);
    traj_msg.coef_x.resize(6 * piece_num);
    traj_msg.coef_y.resize(6 * piece_num);
    traj_msg.coef_z.resize(6 * piece_num);

    for (int i = 0; i < piece_num; ++i) 
    {
        traj_msg.duration[i] = durs(i);
        Piece<5>::CoefficientMat cMat = traj[i].getCoeffMat();
        int i6 = i * 6;
        for (int j = 0; j < 6; j++) 
        {
        traj_msg.coef_x[i6 + j] = cMat(0, j);
        traj_msg.coef_y[i6 + j] = cMat(1, j);
        traj_msg.coef_z[i6 + j] = cMat(2, j);
        }
    }
    traj_msg.start_time = stamp;
    traj_msg.traj_id = traj_id_++;
    
    traj_msg.yaw = yaw;
    traj_pub_.publish(traj_msg);
}

std::string trackManager::plannerStatusToString(const PlannerStatus& status) 
{
    switch (status) {
        case PlannerStatus::INITIALIZATION:
            return "INITIALIZATION";
        case PlannerStatus::REPLANNING:
            return "REPLANNING";
        case PlannerStatus::EMERGENCY:
            return "EMERGENCY";
        default:
            return "UNKNOWN";
    }
}

void trackManager::changePlannerStatus(const PlannerStatus& new_status) 
{
    if (new_status == planner_status_) 
    {
        return;
    }

    planner_status_ = new_status;
}

void trackManager::printPlannerStatus()
{
    std::cout << "Current PlannerStatus is " << plannerStatusToString(planner_status_) << std::endl;
}

}
