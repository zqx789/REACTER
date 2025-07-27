#include <odi_construct/obscluster_finder.h>

namespace odi_construct {

void ObsClusterFinder::init(ros::NodeHandle& nh) 
{ 
  nh_ = nh;
  getParams(nh_);

  obsClusterCount_ = 0;    
  obsclusters_.clear();    
  obscluster_vector_.clear();
  history_obscluster_.clear();
  corner_obster_pairs_.clear();
  update_min_.setZero();
  update_max_.setZero();
  box_infla = 1.5 * Eigen::Vector3d::Ones();

  sdf_map_.reset(new plan_env::SDFMap);
  sdf_map_->initMap(nh_);

  visPtr_ = std::make_shared<visualizer::Visualizer>(nh_);

  int voxel_num = sdf_map_-> getVoxelNum();       
  obscluster_flag_ = std::vector<char>(voxel_num, 0);
  std::fill(obscluster_flag_.begin(), obscluster_flag_.end(), 0);
  resolution_ = sdf_map_->getResolution();

  odomSub_ = nh_.subscribe("odom", 50, &ObsClusterFinder::odomCallbck, this, ros::TransportHints().tcpNoDelay());
  targetOdomSub_ = nh_.subscribe("/target/odom", 50, &ObsClusterFinder::targetOdomCallbck, this, ros::TransportHints().tcpNoDelay());  
  cmdTimer_ = nh_.createTimer(ros::Duration(0.2), &ObsClusterFinder::cmdCallback, this);
  visTimer_ = nh_.createTimer(ros::Duration(0.1), &ObsClusterFinder::visCallback, this);
}

void ObsClusterFinder::getParams(ros::NodeHandle& nh)
{
    nh.getParam("/odi_construct/minCellInCluster", minCellInCluster);
    nh.getParam("/odi_construct/DownSample", downSample);                
    nh.getParam("/odi_construct/CornerHorizonDist", cornerHorizonDist);                
    nh.getParam("/odi_construct/CornerZDist", cornerZDist);                
}

void ObsClusterFinder::cmdCallback(const ros::TimerEvent& e)
{ 
  searchObsClusters();
  overlapRecheck();
  cornerDection(6);

  convertObsClusters(corner_obscluster_, corner_obster_pairs_);
  convertObsClusters(obsclusters_, obscluster_vector_);
  int num = sdf_map_ -> countOccVoxelNum();
  ROS_INFO_THROTTLE(1.0, "OccVoxelNum is: %d", num);
}

void ObsClusterFinder::visCallback(const ros::TimerEvent& e)
{ 
    visPtr_ -> visualizeCuboids(obscluster_vector_, visualizer::ORANGE, 0.4, "all_obsclusters");
    visPtr_ -> visualizeCuboids(corner_obster_pairs_, visualizer::RED, 0.4, "corner_obsclusters");
    visPtr_ -> visualizeCuboid(update_min_, update_max_,visualizer::GREEN, "update_region");
    visPtr_ -> visualizeCuboid(target_box_min_, target_box_max_, visualizer::BLUE, "target_box");

    ROS_INFO_THROTTLE(1.0, "obsclusters size is: %d", obsclusters_.size());
    ROS_INFO_THROTTLE(1.0, "corner obscluster size is: %d", corner_obscluster_.size());
}

void ObsClusterFinder::odomCallbck(const nav_msgs::Odometry& msg) 
{   
    odom_ = msg;
    cur_drone_pos_.x() = odom_.pose.pose.position.x;
    cur_drone_pos_.y() = odom_.pose.pose.position.y;
    cur_drone_pos_.z() = odom_.pose.pose.position.z;
}

void ObsClusterFinder::targetOdomCallbck(const nav_msgs::Odometry& msg)
{   
    target_odom_ = msg;
    cur_target_pos_.x() = target_odom_.pose.pose.position.x;
    cur_target_pos_.y() = target_odom_.pose.pose.position.y;
    cur_target_pos_.z() = target_odom_.pose.pose.position.z;

    cur_target_vel_.x() = target_odom_.twist.twist.linear.x;
    cur_target_vel_.y() = target_odom_.twist.twist.linear.y;
    cur_target_vel_.z() = target_odom_.twist.twist.linear.z;
    
    target_box_min_ = cur_target_pos_ - box_infla;
    target_box_max_ = cur_target_pos_ + box_infla;
}

shared_ptr<plan_env::SDFMap> ObsClusterFinder::getMap()
{
    return this -> sdf_map_;
}

void ObsClusterFinder::searchObsClusters() 
{
  overlapClusters_.clear();
  ros::Time t1 = ros::Time::now();

  
  sdf_map_ -> getUpdatedBox(update_min_, update_max_, true);
  for (auto iter = obsclusters_.begin(); iter != obsclusters_.end(); ++iter) 
  { 
    if (haveOverlap(iter->box_min_, iter->box_max_, update_min_, update_max_)) 
    {
      overlapClusters_.push_back(&(*iter));
    } 
  }
  
  Eigen::Vector3d box_min, box_max;
  sdf_map_->getBox(box_min, box_max);        
  for (int k = 0; k < 3; ++k)                
  {
    update_min_[k] = max(update_min_[k], box_min[k]);
    update_max_[k] = min(update_max_[k], box_max[k]);
  }

  Eigen::Vector3i min_id, max_id;
  sdf_map_->posToIndex(update_min_, min_id);
  sdf_map_->posToIndex(update_max_, max_id);

  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
      for (int z = min_id(2); z <= max_id(2); ++z) 
      { 
        Eigen::Vector3i cur(x, y, z);
        if (obscluster_flag_[toadr(cur)] == 0 && isKnownOccupied(cur)) 
        {   
            expandObsCluster(cur);
        }
      }
  ROS_WARN_THROTTLE(2.0, "ObsCluster searching time is: %lf", (ros::Time::now() - t1).toSec());
  ROS_WARN_THROTTLE(2.0, "ObsCluster number is: %d", obsclusters_.size());
}

void ObsClusterFinder::expandObsCluster(const Eigen::Vector3i& first) 
{  
  auto t1 = ros::Time::now();

  std::queue<Eigen::Vector3i> cell_queue;         
  std::vector<Eigen::Vector3d> expanded;          
  Eigen::Vector3d pos;

  sdf_map_ -> indexToPos(first, pos);
  expanded.push_back(pos);
  cell_queue.push(first);
  obscluster_flag_[toadr(first)] = 1;             

  while (!cell_queue.empty()) 
  {
    auto cur = cell_queue.front();
    cell_queue.pop();
    auto nbrs = allNeighbors(cur);
    for (auto nbr : nbrs) 
    {
      int adr = toadr(nbr);
      if (obscluster_flag_[adr] == 1 || !sdf_map_->isInBox(nbr) || !(isKnownOccupied(nbr)))
      continue;

      sdf_map_->indexToPos(nbr, pos);      
      expanded.push_back(pos);
      cell_queue.push(nbr);
      obscluster_flag_[adr] = 1;
    }
  }

  if (expanded.size() < minCellInCluster)
  {
      return;
  }

  ObsCluster obscluster;
  obscluster.cells_ = expanded;
  computeObsClusterInfo(obscluster);
  obsclusters_.push_back(obscluster);
}

void ObsClusterFinder::mergeTwoObsCluster(ObsCluster& ftr1, const ObsCluster& ftr2) 
{
  ftr1.cells_.insert(ftr1.cells_.end(), ftr2.cells_.begin(), ftr2.cells_.end());

  ftr1.box_max_ = ftr1.cells_.front();
  ftr1.box_min_ = ftr1.cells_.front();
  for (auto cell : ftr1.cells_) 
  {
    for (int i = 0; i < 3; ++i)       
    {
      ftr1.box_min_[i] = min(ftr1.box_min_[i], cell[i]);
      ftr1.box_max_[i] = max(ftr1.box_max_[i], cell[i]);
    }
  }
  ftr1.geo_center_ = (ftr1.box_min_ + ftr1.box_max_)/2.0;
  
}

void ObsClusterFinder::computeObsClusterInfo(ObsCluster& ftr) 
{
  ftr.box_max_ = ftr.cells_.front();
  ftr.box_min_ = ftr.cells_.front();
  for (auto cell : ftr.cells_) 
  {
    for (int i = 0; i < 3; ++i)       
    {
      ftr.box_min_[i] = min(ftr.box_min_[i], cell[i]);
      ftr.box_max_[i] = max(ftr.box_max_[i], cell[i]);
    }
  }
  ftr.id_ = obsClusterCount_ ++;
  ftr.geo_center_ = (ftr.box_min_ + ftr.box_max_)/2.0;
}

void ObsClusterFinder::downsample(
    const vector<Eigen::Vector3d>& cluster_in, vector<Eigen::Vector3d>& cluster_out) 
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloudf(new pcl::PointCloud<pcl::PointXYZ>);
  for (auto cell : cluster_in)
    cloud->points.emplace_back(cell[0], cell[1], cell[2]);

  const double leaf_size = sdf_map_->getResolution() * downSample;  
  pcl::VoxelGrid<pcl::PointXYZ> sor;
  sor.setInputCloud(cloud);
  sor.setLeafSize(leaf_size, leaf_size, leaf_size);
  sor.filter(*cloudf);

  cluster_out.clear();
  for (auto pt : cloudf->points)
    cluster_out.emplace_back(pt.x, pt.y, pt.z);
}

inline vector<Eigen::Vector3i> ObsClusterFinder::allNeighbors(const Eigen::Vector3i& voxel) 
{
  vector<Eigen::Vector3i> neighbors(26);
  Eigen::Vector3i tmp;
  int count = 0;
  for (int x = -1; x <= 1; ++x)
    for (int y = -1; y <= 1; ++y)
      for (int z = -1; z <= 1; ++z) {
        if (x == 0 && y == 0 && z == 0) continue;
        tmp = voxel + Eigen::Vector3i(x, y, z);
        neighbors[count++] = tmp;
      }
  return neighbors;
}

inline bool ObsClusterFinder::isUnknown(const Eigen::Vector3i& idx) {
  return sdf_map_->getOccupancy(idx) == plan_env::SDFMap::UNKNOWN;
}

inline bool ObsClusterFinder::isKnownFree(const Eigen::Vector3i& idx) {
  return sdf_map_->getOccupancy(idx) == plan_env::SDFMap::FREE;
}

inline bool ObsClusterFinder::isKnownOccupied(const Eigen::Vector3i& idx) {
  return sdf_map_->getOccupancy(idx) == plan_env::SDFMap::OCCUPIED;
}

inline int ObsClusterFinder::toadr(const Eigen::Vector3i& idx) 
{
  return sdf_map_->toAddress(idx);
}

bool ObsClusterFinder::haveOverlap( const Eigen::Vector3d& min1, const Eigen::Vector3d& max1, 
                                    const Eigen::Vector3d& min2, const Eigen::Vector3d& max2) 
{
  
  Eigen::Vector3d bmin, bmax;
  for (int i = 0; i < 3; ++i) {
    bmin[i] = max(min1[i], min2[i]);
    bmax[i] = min(max1[i], max2[i]);
    if (bmin[i] > bmax[i] + 1e-3) return false;
  }
  return true;
}

void ObsClusterFinder::overlapRecheck()
{   
    std::lock_guard<std::mutex> lock(obsclusters_mutex);
    Eigen::Vector3d infla(0.03, 0.03, 0.03);
    for (auto it1 = obsclusters_.begin(); it1 != obsclusters_.end(); ++it1) 
    {
        auto it2 = it1;
        ++it2;  
        while (it2 != obsclusters_.end()) 
        {
            
            if (haveOverlap(it1 -> box_min_ - infla, it1 -> box_max_ + infla, 
                            it2 -> box_min_ - infla, it2 -> box_max_ + infla)) 
            {   
                mergeTwoObsCluster(*it1, *it2);
                obsClusterCount_--;
                
                it2 = obsclusters_.erase(it2);  
            } else {
                ++it2;  
            }
        }
    }
}

void ObsClusterFinder::convertObsClusters(const std::list<ObsCluster>& obsclusters,
                                          std::vector<std::pair<Eigen::Vector3d,Eigen::Vector3d>>& data) 
{
    data.clear();
    Eigen::Vector3d infla(0.1, 0.1, 0.1);
    for (const auto& cluster : obsclusters) 
    {
        data.emplace_back(cluster.box_min_ - infla, cluster.box_max_ + infla);
    }
}

std::list<ObsCluster> ObsClusterFinder::getObsCluster()
{ 
  return obsclusters_;
}

std::pair<bool, int> ObsClusterFinder::cornerDection(int M) 
{   
    corner_obscluster_.clear();
    
    if (history_obscluster_.size() >= M) 
    {
        history_obscluster_.pop_front();
    }
    history_obscluster_.push_back(obsclusters_);          
    if (history_obscluster_.size() < M)                   
    {
        return {false, 0}; 
    }

    std::list<ObsCluster> unchanged_group;
    unchanged_group.clear();
    auto it_first_time = history_obscluster_.front().begin();

    for (int i = 0; i < history_obscluster_.front().size(); ++i, ++it_first_time) 
    {
        bool unchanged = true;                 
        bool exists_in_all_time_points = true; 
        const auto& reference_cluster = *it_first_time;
        
        for (const auto& snapshot : history_obscluster_) 
        {
            auto it_current_time = snapshot.begin();
            std::advance(it_current_time, i);

            if (std::distance(snapshot.begin(), it_current_time) < i) {
                exists_in_all_time_points = false;
                break;
            }

            const auto& current_cluster = *it_current_time;
            
            if (current_cluster.box_min_ != reference_cluster.box_min_ || current_cluster.box_max_ != reference_cluster.box_max_) 
            {
                unchanged = false;
                break;
            }
        }

        if (exists_in_all_time_points && unchanged) {
            unchanged_group.push_back(reference_cluster);
        }
    }

    auto minDistanceToBox = [](const Eigen::Vector3d& pos, const Eigen::Vector3d& min, const Eigen::Vector3d& max) 
    {
        if ((pos.array() >= min.array()).all() && (pos.array() <= max.array()).all()) 
        {
            return 0.0; 
        }
        Eigen::Vector3d d = (pos.array() < min.array()).select(min - pos, 0.0) +
                            (pos.array() > max.array()).select(pos - max, 0.0);
        return d.norm(); 
    };

    for (auto iter = unchanged_group.begin(); iter != unchanged_group.end(); ++iter) 
    { 
      double z_dist = std::min({std::fabs(cur_target_pos_.z() - iter->geo_center_.z()),
                                std::fabs(cur_target_pos_.z() - iter->box_min_.z()),
                                std::fabs(cur_target_pos_.z() - iter->box_max_.z())});
      double horizontal_dist = minDistanceToBox(cur_target_pos_, iter ->box_min_, iter ->box_max_);
      
      if (fabs(z_dist) > cornerHorizonDist || horizontal_dist > cornerZDist)
      {
        continue;
      }
      
      if (haveOverlap(iter->box_min_, iter->box_max_, target_box_min_, target_box_max_)) 
      {
        corner_obscluster_.push_back(*iter);
      } 
    }

    if (!corner_obscluster_.empty())
    {   
        Eigen::Vector3d direction;
        if (cur_target_vel_.norm() < 0.05)
        {
            direction = cur_target_pos_ - cur_drone_pos_; 
        }
        else
        {
            direction = cur_target_vel_;
        }
        
        std::pair<bool, int> corner_indicator = checkBoxRelVel(corner_obscluster_, direction, cur_target_pos_);
        return corner_indicator;
    }
    else
    {
        return {false, 0};
    }
     
}

std::pair<bool, int> ObsClusterFinder::checkBoxRelVel(const std::list<ObsCluster>& corner_obscluster_, 
                                                      const Eigen::Vector3d& direction,
                                                      const Eigen::Vector3d& point) 
{
    bool all_left = true, all_right = true;
    for (const auto& obs : corner_obscluster_) 
    {      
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

}