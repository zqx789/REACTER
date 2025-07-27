#include "poly_prediction/poly_prediction.h"
namespace poly_prediction
{

void polyPredict::init(ros::NodeHandle& nh)
{   
    nh_ = nh;
    pastObserveReceived_ = false;
    last_sample_time = ros::Time::now();
    prediction_pts_.clear();
    observation_pts_.clear();
    past_observation_.clear();

    nh_.getParam("/target_prediction/PolyOrder", order_); 
    nh_.getParam("/target_prediction/SampleInterval", sampleInterval); 
    nh_.getParam("/target_prediction/MaxPastObserNum", maxPastObserNum);
    nh_.getParam("/target_prediction/MaxFurtPredicNum", maxFurtPredicNum);
    nh_.getParam("/target_prediction/DistConstraint", distConstraint); 

    visPtr_  = std::make_shared<visualizer::Visualizer>(nh_);
    detectSub_ = nh_.subscribe("/target/odom", 10, &polyPredict::detectTargetCallback, this, ros::TransportHints().tcpNoDelay()); 
    visTimer_ = nh_.createTimer(ros::Duration(0.2), &polyPredict::visCallback, this);
}

void polyPredict::visCallback(const ros::TimerEvent& e)
{   
    visPtr_ -> visualizeWaypoints(observation_pts_, visualizer::WHITE, "past_observation");
    visPtr_ -> visualizeWaypoints(prediction_pts_, visualizer::PINK, "future_prediction");
}

bool polyPredict::conductPrediction(const int& replanTimeHorizon,
                                    target_prediction::PredictionArray& predictMsg)
{   
    if (!pastObserveReceived_)
    {   
        ROS_INFO_THROTTLE(1.0, "Prediction failed 01: observation queue not enough");
        return false;
    }

    visPtr_-> vec4dTo3d(past_observation_, observation_pts_);
    bool obserValidFlag = pointValidCheck(observation_pts_, distConstraint);
    if (!obserValidFlag)
    {
        ROS_INFO("Prediction failed 02: The observation distance exceeds the constraint.");
        return false;
    }

    while (target_obser_lock_.test_and_set());
    auto past_obser = past_observation_;                       
    target_obser_lock_.clear();                                
    std::vector<Eigen::Vector4d> target_relative_obser;        
    std::vector<double> history_weight_list;                   
    
    getTargetWeight(past_obser,                                
                    target_relative_obser,                     
                    history_weight_list);                      
    fitCurve(target_relative_obser, history_weight_list);      
    getFuturePredict(past_obser,                               
                     replanTimeHorizon,                        
                     predictMsg);                              

    std::vector<Eigen::Vector3d> predictPts;
    predArrayToPts(predictMsg, predictPts);

    bool predValidFlag = pointValidCheck(predictPts, distConstraint);
    if (!predValidFlag)
    {
        ROS_INFO_THROTTLE(1.0, "Prediction failed 02: The predict distance exceeds the constraint.");
        return false;
    }
    visPtr_ -> visualizeWaypoints(observation_pts_, visualizer::WHITE, "past_observation");
    visPtr_ -> visualizeWaypoints(predictPts, visualizer::PINK, "future_prediction");

    future_prediction_ = predictMsg;                           
    return true;
}

bool polyPredict::pointValidCheck(const std::vector<Eigen::Vector3d>& points, 
                                  const double& constrainDist)
{   
    if (points.size() < 2)
    {
        ROS_INFO_THROTTLE(1.0, "Too few points in vector");
        return false;
    }

    for (size_t i = 1; i < points.size(); ++i) 
    {
        if ((points[i] - points[i - 1]).norm() > constrainDist) 
        {
            return false;
        }
    }
    return true;
}

void polyPredict::detectTargetCallback(const nav_msgs::Odometry& target_state)
{   
    ros::Time cur_time = ros::Time::now();
    double elapsed_time_ms = (cur_time - last_sample_time).toSec() * 1000.0;

    if (elapsed_time_ms >= sampleInterval)     
    {
        static bool predict_initialized = false;                     
        Eigen::Vector4d state(target_state.pose.pose.position.x,
                              target_state.pose.pose.position.y,
                              target_state.pose.pose.position.z,                                   
                              target_state.header.stamp.toSec());    
        if(!predict_initialized)
        {
            past_observation_.emplace_back(state);        
            if(past_observation_.size() >= maxPastObserNum)
            {
                predict_initialized = true;
                pastObserveReceived_ = true;
                triger_time_ = ros::Time::now();
            }            
        }
        else
        {
            past_observation_.erase(past_observation_.begin());
            past_observation_.emplace_back(state);        
        }
        last_sample_time = cur_time;
    }
}

void polyPredict::getTargetWeight(std::vector<Eigen::Vector4d>& past_observation_,            
                                  std::vector<Eigen::Vector4d>& target_relative_time_obser,   
                                  std::vector<double>& history_weight_list)                   
{   
    if (!pastObserveReceived_)
    {
        return;
    }
     
    target_relative_time_obser = past_observation_;
    std::vector<double> history_time_list;           

    double time_temp = 0;
    history_time_init_ = target_relative_time_obser.front()(3);
    
    for(int i = 0; i < maxPastObserNum; i++)
    {
        time_temp = target_relative_time_obser[i](3) - history_time_init_;
        history_time_list.push_back(time_temp);
        target_relative_time_obser[i](3) = time_temp;
    }
    
    for(int i = 0; i < maxPastObserNum; i++)
    {
        history_weight_list.push_back(1.0);
    }
}


void polyPredict::fitCurve(const std::vector<Eigen::Vector4d>& observations,
                           const std::vector<double>& weights) 
{
    int n = observations.size();
    Eigen::MatrixXd A(n, order_ + 1); 
    Eigen::MatrixXd B(n, 3); 
    Eigen::VectorXd W(n);    

    for (int i = 0; i < n; ++i) 
    {
        double t = observations[i][3]; 
        for (int j = 0; j <= order_; ++j) {
            A(i, j) = std::pow(t, j); 
        }
        B(i, 0) = observations[i][0] * weights[i]; 
        B(i, 1) = observations[i][1] * weights[i]; 
        B(i, 2) = observations[i][2] * weights[i]; 
        W(i) = weights[i]; 
    }

    Eigen::MatrixXd W_diag = W.asDiagonal();
    Eigen::MatrixXd A_weighted = W_diag * A;
    Eigen::MatrixXd B_weighted = W_diag * B;

    Eigen::HouseholderQR<Eigen::MatrixXd> qr(A_weighted);
    coeffs_ = qr.solve(B_weighted);
}

Eigen::Vector3d polyPredict::evaluatePos(double t) 
{
    Eigen::VectorXd powers(order_ + 1);
    for (int i = 0; i <= order_; ++i) {
        powers[i] = std::pow(t, i);
    }

    Eigen::Vector3d point;
    point.x() = powers.dot(coeffs_.col(0));
    point.y() = powers.dot(coeffs_.col(1));
    point.z() = powers.dot(coeffs_.col(2));
    return point;
}

Eigen::Vector3d polyPredict::evaluateVel(double t) 
{
    Eigen::Vector3d velocity(0, 0, 0);
    Eigen::VectorXd powers(order_);  
    
    for (int i = 1; i <= order_; ++i) {
        double power_term = i * std::pow(t, i - 1); 
        velocity.x() += power_term * coeffs_(i, 0); 
        velocity.y() += power_term * coeffs_(i, 1); 
        velocity.z() += power_term * coeffs_(i, 2); 
    }
    return velocity; 
}

void polyPredict::getFuturePredict(const std::vector<Eigen::Vector4d>& past_obser,    
                                   const int& replanTimeHorizon,                      
                                   target_prediction::PredictionArray& predictMsg)    
{   
    double t_base = ros::Time::now().toSec() - past_obser.front()(3);    
    for (int i = 0; i < maxFurtPredicNum; i++)   
    {   
        target_prediction::Prediction tem_predict;
        double t = t_base + i* sampleInterval / 1000.0 + replanTimeHorizon / 1000.0 ;   
        ros::Time t_absolute = ros::Time(t + past_obser.front()(3));                    

        Eigen::Vector3d predicted_point_pos = evaluatePos(t);
        Eigen::Vector3d predicted_point_vel = evaluateVel(t);

        tem_predict.position.x = predicted_point_pos.x();
        tem_predict.position.y = predicted_point_pos.y();
        tem_predict.position.z = predicted_point_pos.z();
        tem_predict.velocity.x = predicted_point_vel.x();
        tem_predict.velocity.y = predicted_point_vel.y();
        tem_predict.velocity.z = predicted_point_vel.z();
        tem_predict.time_stamp = t_absolute;

        predictMsg.PredArray.push_back(tem_predict);
    }
    future_prediction_ = predictMsg;
    return;
}

void polyPredict::predArrayToPts(const target_prediction::PredictionArray& future_prediction,    
                                 std::vector<Eigen::Vector3d>& prediction_pts)
{ 
    if (future_prediction.PredArray.size() == 0)
    {
        ROS_INFO("No element in PredictionArray");
        return;
    }
    
    prediction_pts.clear();
    for (int i = 0; i < future_prediction.PredArray.size(); i++)
    {
        Eigen::Vector3d temp_pos(future_prediction.PredArray[i].position.x,
                                future_prediction.PredArray[i].position.y,
                                future_prediction.PredArray[i].position.z);
        prediction_pts.push_back(temp_pos);
    }
}

}