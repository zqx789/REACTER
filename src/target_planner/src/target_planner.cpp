#include <target_planner/target_planner.h>

namespace target_planner {

void TargetPlanner::init(ros::NodeHandle& nh)
{
    nh_ = nh;
    setParams(nh_);
    waypts_input_completed_ = false;
    traj_id_ = 0;

    visPtr_  = std::make_shared<visualization::Visualization>(nh_);
    jerkOpt_ = std::make_shared<minco::MINCO_S3NU>();

    input_waypts_sub_ = nh_.subscribe("manual_input_waypoints", 10, &TargetPlanner::inputWayptsCallback, this);
    traj_pub_ = nh_.advertise<quadrotor_msgs::PolyTraj>("trajectory", 1);
    cmd_timer_ = nh.createTimer(ros::Duration(1), &TargetPlanner::cmdCallback, this);
}

void TargetPlanner::setParams(ros::NodeHandle& nh)
{
    nh.param("/target_planner/max_vel", max_vel, 0.2);
    nh.param("/target_planner/max_acc", max_acc, 1.5);
}

void TargetPlanner::inputWayptsCallback(const nav_msgs::Path::ConstPtr& msg)
{
    int num_points = msg->poses.size();
    waypoints.resize(3, num_points);

    for (int i = 0; i < num_points; ++i)
    {
        waypoints(0, i) = msg->poses[i].pose.position.x;
        waypoints(1, i) = msg->poses[i].pose.position.y;
        waypoints(2, i) = msg->poses[i].pose.position.z;
    }
    waypts_input_completed_ = true;
    ROS_INFO("Received %d waypoints and stored in manual_waypts matrix.", num_points);
    
    JerkOptimize();
    display_input_waypts = convertMatrixToVector(waypoints);
}


std::vector<Eigen::Vector3d> TargetPlanner::convertMatrixToVector(const Eigen::MatrixXd &waypts)
{
    std::vector<Eigen::Vector3d> pos;
    pos.reserve(waypts.cols());
    for (int i = 0; i < waypts.cols(); ++i)
    {
        Eigen::Vector3d vec = waypts.col(i);
        pos.push_back(vec);
    }

    return pos;
}

Eigen::VectorXd TargetPlanner::allocateTime(const Eigen::MatrixXd &wayPs, double vel, double acc)
{
    int N = (int)(wayPs.cols()) - 1;
    Eigen::VectorXd durations(N);
    if (N > 0)
    {
        Eigen::Vector3d p0, p1;
        double dtxyz, D, acct, accd, dcct, dccd, t1, t2, t3;
        for (int k = 0; k < N; k++)
        {
            p0 = wayPs.col(k);
            p1 = wayPs.col(k + 1);
            D = (p1 - p0).norm();

            acct = vel / acc;
            accd = (acc * acct * acct / 2);
            dcct = vel / acc;
            dccd = acc * dcct * dcct / 2;

            if (D < accd + dccd)
            {
                t1 = sqrt(acc * D) / acc;
                t2 = (acc * t1) / acc;
                dtxyz = t1 + t2;
            }
            else
            {
                t1 = acct;
                t2 = (D - accd - dccd) / vel;
                t3 = dcct;
                dtxyz = t1 + t2 + t3;
            }

            durations(k) = dtxyz;
        }
    }

    return durations;
}

void TargetPlanner::JerkOptimize()
{
    if (!waypts_input_completed_)
    {
        return;
    }

    iS.setZero();
    fS.setZero();

    iS.col(0) << waypoints.leftCols<1>();             
    fS.col(0) << waypoints.rightCols<1>();            
    ts = allocateTime(waypoints, max_vel, max_acc);   

    jerkOpt_->setConditions(iS, fS, waypoints.cols() - 1);
    jerkOpt_->setParameters(waypoints.block(0, 1, 3, waypoints.cols() - 2), ts);   
    jerkOpt_->getTrajectory(minJerkTraj);
    traj_generate_finished_ = ros::Time::now();
    waypts_input_completed_ = false;
}

void TargetPlanner::pub_traj(const Trajectory<5>& traj, const double& yaw, const ros::Time& stamp)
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
    for (int i = 0; i < piece_num; ++i) {
        traj_msg.duration[i] = durs(i);
        Piece<5>::CoefficientMat cMat = traj[i].getCoeffMat();
        int i6 = i * 6;
        for (int j = 0; j < 6; j++) {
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

void TargetPlanner::cmdCallback(const ros::TimerEvent& e)
{
    visPtr_->visualize_traj (minJerkTraj, "minJerkTraj");   
    pub_traj(minJerkTraj, 1.57, traj_generate_finished_);
}

}
