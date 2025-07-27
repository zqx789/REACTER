#include <path_planning/path_planning.h>

namespace path_planning {

void PathSearcher::init(ros::NodeHandle& nh) 
{ 
  nh_ = nh;
  getParams(nh_);
  odom_received_ = target_odom_received_ = false;
  sampledViewpts_.clear();
  frontEndWpts_.clear();
  xiVector_.clear();
  time_init_ = ros::Time::now();

  obsFinder_.reset(new odi_construct::ObsClusterFinder);
  obsFinder_-> init(nh_);

  polyPredictPtr_.reset(new poly_prediction::polyPredict);
  polyPredictPtr_-> init(nh_);

  envComCalPtr_.reset(new odi_construct::EnvComplexityCal);
  envComCalPtr_ -> init(nh_);

  randSampler_.reset(new odi_construct::RandomSample);
  randSampler_ -> setMap(obsFinder_ -> getMap());

  graphSearchPtr_.reset(new path_planning::GraphSearch(nh_, obsFinder_ -> getMap()));

  visPtr_ = std::make_shared<visualizer::Visualizer>(nh_);

  odomSub_ = nh_.subscribe("odom", 50, &PathSearcher::odomCallbck, this, ros::TransportHints().tcpNoDelay());
  targetOdomSub_ = nh_.subscribe("/target/odom", 50, &PathSearcher::targetOdomCallbck, this, ros::TransportHints().tcpNoDelay());  
  cmdTimer_ = nh_.createTimer(ros::Duration(0.05), &PathSearcher::visCallback, this);

  xiPub_ = nh_.advertise<std_msgs::Float64>("/xi", 1000);
}

void PathSearcher::getParams(ros::NodeHandle& nh)
{
    
    nh.getParam("/path_planning/radiusMin", radiusMin_);
    nh.getParam("/path_planning/radiusMax", radiusMax_);               
    nh.getParam("/path_planning/viewptSampleNum", viewptSampleNum_);            
}

shared_ptr<plan_env::SDFMap> PathSearcher::getMap()
{
    return obsFinder_ -> getMap();
}

void PathSearcher::visCallback(const ros::TimerEvent& e)
{   
    visPtr_ -> visualizeWaypoints2(sampledViewpts_);           
    visPtr_ -> visualizeWaypoints(frontEndWpts_, visualizer::GREEN, "frontEndWayPts");
    visPtr_ -> visualizePath(frontEndWpts_);
    
    double elapse_time = (ros::Time::now() - time_init_).toSec();
    if (elapse_time > 30 && cur_target_vel_.norm() < 0.03)
    {   
        saveToCSV(xiVector_,"/home/zqx/paper_data/Original_data/pia1/pia_Xi.csv");
    }
}

void PathSearcher::saveToCSV(const std::vector<double>& data, 
                             const std::string& filename)
{   
    if (data.empty())
    {
        ROS_INFO("No data in queue");
        return;
    }
    
    std::ofstream file(filename);
    if (!file.is_open())
    {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }

    file << "value\n";             
    for (const auto& val : data)   
    {
        file << val << "\n";
    }

    file.close();
    std::cout << "Data saved to " << filename << std::endl;
}

void PathSearcher::odomCallbck(const nav_msgs::Odometry& msg) 
{   
    if (!odom_received_)
    {
      odom_received_ = true;   
    }
    odom_ = msg;
    cur_drone_pos_.x() = odom_.pose.pose.position.x;
    cur_drone_pos_.y() = odom_.pose.pose.position.y;
    cur_drone_pos_.z() = odom_.pose.pose.position.z;
}

void PathSearcher::targetOdomCallbck(const nav_msgs::Odometry& msg)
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

bool PathSearcher::conductPlanning(const Eigen::Vector3d& replanStartPts,              
                                   const int& replanTimeHorizon,                       
                                   std::vector<FrontEndPts>& frontEndMsg,              
                                   target_prediction::PredictionArray& predictMsg,     
                                   std::vector<std::pair<double ,double>>& xiPairMsg)  
{ 
  frontEndMsg.clear();
  sampledViewpts_.clear();
  Eigen::Vector3d bearing_vector = cur_drone_pos_ - cur_target_pos_;
  std::list<odi_construct::ObsCluster> obsclust;                                  
  obsclust.clear();

  ros::Time t_start_1 = ros::Time::now();
  obsclust = obsFinder_ -> getObsCluster();
  double time_obscluster_update = (ros::Time::now() - t_start_1).toSec() * 1000.0;
  ROS_INFO_STREAM("ObsClusters upadate time: " << time_obscluster_update << " ms");

  ros::Time t_start_2 = ros::Time::now();
  std::pair<bool, int> corner_flag = obsFinder_ -> cornerDection(6);              
  double time_corner_detection = (ros::Time::now() - t_start_2).toSec() * 1000.0;
  ROS_INFO_STREAM("Corner detection time: " << time_corner_detection << " ms");
  target_prediction::PredictionArray future_prediction;                           
  std::vector<Eigen::Vector3d> prediction_pts;                                    

  ros::Time t_start_3 = ros::Time::now();
  bool predict_flag = polyPredictPtr_ -> conductPrediction(replanTimeHorizon,     
                                                           future_prediction);    
  double time_target_prediction = (ros::Time::now() - t_start_3).toSec() * 1000.0;
  ROS_INFO_STREAM("Target prediction time: " << time_target_prediction << " ms");
  if (!predict_flag)
  { 
    ROS_WARN("Prediction failed");
    return false;
  }
  polyPredictPtr_ -> predArrayToPts(future_prediction, prediction_pts);           
  predictMsg = future_prediction;
  ros::Time t_start_4 = ros::Time::now();
  std::vector<std::pair<double ,double>> xiPairArray;                    
  envComCalPtr_ -> calEnvComplexity(obsclust, future_prediction, xiPairArray);     
  double time_ec_cauculation = (ros::Time::now() - t_start_4).toSec() * 1000.0;
  ROS_INFO_STREAM("EC calculation time: " << time_ec_cauculation << " ms");
  xiPairMsg = xiPairArray;                                               
  
  ros::Time t_start_5 = ros::Time::now();
  sampledViewpts_.resize(static_cast<int>(future_prediction.PredArray.size()));
  bool sample_flag = randSampler_ -> getTotalSample(future_prediction,         
                                                    xiPairArray,               
                                                    radiusMin_,                
                                                    radiusMax_,                
                                                    viewptSampleNum_,          
                                                    corner_flag,               
                                                    bearing_vector,            
                                                    sampledViewpts_);          
  double time_viewpoint_sampling = (ros::Time::now() - t_start_5).toSec() * 1000.0;
  ROS_INFO_STREAM("Viewpoints sampling time: " << time_viewpoint_sampling << " ms");

  if (!sample_flag)
  { 
    ROS_WARN("CreateGraph failed");
    return false;
  }                                                    
  sampledViewpts_.front().clear();                              
  sampledViewpts_.front().push_back(replanStartPts);     
  ros::Time t_start_6 = ros::Time::now();
  bool graph_flag = graphSearchPtr_ -> createGraph(prediction_pts,        
                                                   sampledViewpts_);      
  double time_graph_searching = (ros::Time::now() - t_start_6).toSec() * 1000.0;
  ROS_INFO_STREAM("Graph searching time: " << time_graph_searching << " ms");
  
  if (!graph_flag)
  { 
    ROS_WARN("CreateGraph failed");
    return false;
  }
  frontEndWpts_ = graphSearchPtr_ ->calOptPath();
  for (size_t i = 0; i < frontEndWpts_.size(); i++)
  {   
      FrontEndPts tem_pts(future_prediction.PredArray[i].time_stamp, frontEndWpts_[i]);
      frontEndMsg.push_back(tem_pts);
  }

  std_msgs::Float64 msg;
  double tempXi = xiPairArray.front().first + xiPairArray.front().second;
  msg.data = tempXi;
  xiPub_.publish(msg);
  
  if (cur_target_vel_.norm() > 0.05)
  {
    xiVector_.push_back(tempXi);
  }
  
  return true;
} 

std::vector<Eigen::Vector3d>& PathSearcher::getFrontEndPath()
{
  return frontEndWpts_;
}

void PathSearcher::frontEndMsgToPts(const std::vector<FrontEndPts>& frontEndMsg,
                                std::vector<Eigen::Vector3d>& frontEndPts)
{
    frontEndPts.clear();
    frontEndPts.resize(frontEndMsg.size());

    
    for (size_t i = 0; i < frontEndPts.size(); ++i) 
    {
        frontEndPts[i] = frontEndMsg[i].position;
    }
}

void PathSearcher::predArrayToPts(const target_prediction::PredictionArray& future_prediction,    
                                  std::vector<Eigen::Vector3d>& prediction_pts)
{ 
    if (future_prediction.PredArray.size() == 0)
    {
        ROS_INFO("No element in PredictionArray");
        return;
    }
    
    prediction_pts.clear();
    for (size_t i = 0; i < future_prediction.PredArray.size(); i++)
    {
        Eigen::Vector3d temp_pos(future_prediction.PredArray[i].position.x,
                                future_prediction.PredArray[i].position.y,
                                future_prediction.PredArray[i].position.z);
        prediction_pts.push_back(temp_pos);
    }
}

void PathSearcher::getCloudAroundRoute(const std::vector<Eigen::Vector3d>& route, 
                                       double inflate_radius,                     
                                       double inflate_line,                       
                                       std::vector<Eigen::Vector3d>& cloud)       
{
    cloud.clear(); 
    std::unordered_set<int> unique_indices; 

    for (size_t i = 0; i < route.size() - 1; ++i) 
    {
        const Eigen::Vector3d& start_pos = route[i];
        const Eigen::Vector3d& end_pos = route[i + 1];

        Eigen::Vector3i start_index, end_index;
        obsFinder_->sdf_map_->posToIndex(start_pos, start_index);
        obsFinder_->sdf_map_->posToIndex(end_pos, end_index); 
        Eigen::Vector3d line_segment = end_pos - start_pos;
        double line_segment_length = line_segment.norm();

        if (line_segment_length < std::numeric_limits<double>::epsilon()) 
        {
            std::cout << "The start point coincides with the end point." << std::endl;
            continue;
        }
 
        Eigen::Vector3d line_dir = line_segment / line_segment_length;
        Eigen::Vector3d start_infla = start_pos - inflate_line * line_dir;     
        Eigen::Vector3d end_infla = end_pos + inflate_line * line_dir;

        double resolution = obsFinder_->sdf_map_->getResolution();
        int num_steps = static_cast<int>(std::ceil((end_infla - start_infla).norm() / resolution));

        for (int j = 0; j <= num_steps; ++j) 
        {   
            double t = static_cast<double>(j) / num_steps;
            Eigen::Vector3d current_pos = start_infla + t * (end_infla - start_infla);
            
            Eigen::Vector3d arbitrary = (std::abs(line_dir.x()) < 0.99) ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
            Eigen::Vector3d u = line_dir.cross(arbitrary).normalized();
            Eigen::Vector3d v = line_dir.cross(u).normalized();
            
            int grid_radius = static_cast<int>(std::ceil(inflate_radius / resolution));           
            Eigen::Vector3i center_idx;
            obsFinder_->sdf_map_->posToIndex(current_pos, center_idx);

            for (int dx = -grid_radius; dx <= grid_radius; ++dx) 
            {
                for (int dy = -grid_radius; dy <= grid_radius; ++dy) 
                {   
                    
                    Eigen::Vector3d offset = dx * resolution * u + dy * resolution * v;
                    Eigen::Vector3d point = current_pos + offset;

                    Eigen::Vector3i idx; 
                    obsFinder_->sdf_map_->posToIndex(point, idx);
                    int address = obsFinder_->sdf_map_->toAddress(idx);
                    bool occupied_flag =obsFinder_ ->sdf_map_->getOccupancy(idx) == plan_env::SDFMap::FREE   
                                                        ? true : false;
                    if (!occupied_flag && unique_indices.find(address) == unique_indices.end())
                    {   
                        cloud.push_back(point);
                        unique_indices.insert(address);
                    }
                }
            }
        }
    }
}

}