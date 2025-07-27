#pragma once
#include <decomp_ros_utils/data_ros_utils.h>
#include <decomp_util/ellipsoid_decomp.h>
#include <plan_env/sdf_map.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>

#include <Eigen/Core>
#include <memory>
#include <queue>
#include <uav_utils/geo_utils.hpp>
#include <unordered_map>


namespace std 
{
template <typename Scalar, int Rows, int Cols>
struct hash<Eigen::Matrix<Scalar, Rows, Cols>> 
{
  size_t operator()(const Eigen::Matrix<Scalar, Rows, Cols>& matrix) const 
  {
    size_t seed = 0;
    for (size_t i = 0; i < (size_t)matrix.size(); ++i) {
      Scalar elem = *(matrix.data() + i);
      seed ^=
          std::hash<Scalar>()(elem) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    }
    return seed;
  }
};
}  

namespace env 
{
enum State 
{ OPEN,
  CLOSE,
  UNVISITED 
};

struct Node 
{
  Eigen::Vector3i idx;
  bool valid = false;
  State state = UNVISITED;
  double g, h;
  Node* parent = nullptr;
};
typedef Node* NodePtr;

class NodeComparator
{ 
public:
  bool operator()(NodePtr& lhs, NodePtr& rhs) 
  {
    return lhs->g + lhs->h > rhs->g + rhs->h;
  }
};

class Env 
{
static constexpr int MAX_MEMORY = 1 << 18;    
static constexpr double MAX_DURATION = 0.2;

private:
  ros::Publisher hPolyPub_;
  ros::Time t_start_;

  std::unordered_map<Eigen::Vector3i, NodePtr> visited_nodes_;
  shared_ptr<plan_env::SDFMap> sdfMapPtr_;
  
  NodePtr data_[MAX_MEMORY];
  double desired_dist_, theta_clearance_, tolerance_d_;

  inline NodePtr visit(const Eigen::Vector3i& idx) 
  {
    auto iter = visited_nodes_.find(idx);
    if (iter == visited_nodes_.end()) 
    { 
      
      auto ptr = data_[visited_nodes_.size()];
      ptr-> idx = idx;
      ptr-> valid = !sdfMapPtr_ -> isOccupied(idx);
      ptr-> state = UNVISITED;
      visited_nodes_[idx] = ptr;
      return ptr;
    } else 
    { 
      return iter->second;
    }
  }

public:
  Env(ros::NodeHandle& nh, shared_ptr<plan_env::SDFMap>& sdfMapPtr) : sdfMapPtr_(sdfMapPtr) 
  {
      hPolyPub_ = nh.advertise<decomp_ros_msgs::PolyhedronArray>("polyhedra", 1);
      nh.getParam("/traj_optimize/desired_dis", desired_dist_);
      nh.getParam("/traj_optimize/tolerance_d", tolerance_d_);
      nh.getParam("/traj_optimize/theta_clearance", theta_clearance_);
      for (int i = 0; i < MAX_MEMORY; ++i) 
      {
        data_[i] = new Node;
      }
  }

  ~Env() 
  {
    for (int i = 0; i < MAX_MEMORY; ++i) 
    {
      delete data_[i];
    }
  }

  bool inline checkRayValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1, double max_dist) const 
  {
    Eigen::Vector3d dp = p1 - p0;
    double dist = dp.norm();
    if (dist > max_dist) 
    {
      return false;
    }
    Eigen::Vector3i idx0 = sdfMapPtr_ -> pos2idx(p0);
    Eigen::Vector3i idx1 = sdfMapPtr_ -> pos2idx(p1);
    Eigen::Vector3i d_idx = idx1 - idx0;
    Eigen::Vector3i step = d_idx.array().sign().cast<int>();
    Eigen::Vector3d delta_t;
    for (int i = 0; i < 3; ++i) 
    {
      delta_t(i) = dp(i) == 0 ? std::numeric_limits<double>::max() : 1.0 / std::fabs(dp(i));
    }
    Eigen::Vector3d t_max;
    for (int i = 0; i < 3; ++i) 
    {
      t_max(i) = step(i) > 0 ? (idx0(i) + 1) - p0(i) / sdfMapPtr_ -> getResolution() : p0(i) / sdfMapPtr_ -> getResolution() - idx0(i);
    }
    t_max = t_max.cwiseProduct(delta_t);
    Eigen::Vector3i rayIdx = idx0;
    while ((rayIdx - idx1).squaredNorm() > 1) 
    {
      if (sdfMapPtr_ -> isOccupied(rayIdx)) 
      {
        return false;
      }
      
      int s_dim = 0;
      for (int i = 1; i < 3; ++i) 
      {
        s_dim = t_max(i) < t_max(s_dim) ? i : s_dim;
      }
      rayIdx(s_dim) += step(s_dim);
      t_max(s_dim) += delta_t(s_dim);
    }
    return true;
  }

  bool inline checkRayValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1) const 
  {
    Eigen::Vector3d dp = p1 - p0;
    Eigen::Vector3i idx0 = sdfMapPtr_ -> pos2idx(p0);
    Eigen::Vector3i idx1 = sdfMapPtr_ -> pos2idx(p1);
    Eigen::Vector3i d_idx = idx1 - idx0;
    Eigen::Vector3i step = d_idx.array().sign().cast<int>();        
    Eigen::Vector3d delta_t;
    for (int i = 0; i < 3; ++i) {
      delta_t(i) = dp(i) == 0 ? std::numeric_limits<double>::max() : 1.0 / std::fabs(dp(i));   
    }
    Eigen::Vector3d t_max;
    for (int i = 0; i < 3; ++i) 
    {
      t_max(i) = step(i) > 0 ? (idx0(i) + 1) - p0(i) / sdfMapPtr_ -> getResolution() : p0(i) / sdfMapPtr_ -> getResolution() - idx0(i);
    }                                                            
    t_max = t_max.cwiseProduct(delta_t);
    Eigen::Vector3i rayIdx = idx0;
    while ((rayIdx - idx1).squaredNorm() > 1) 
    {
      if (sdfMapPtr_ -> isOccupied(rayIdx)) 
      {
        return false;
      }
      
      int s_dim = 0;
      for (int i = 1; i < 3; ++i) 
      {
        s_dim = t_max(i) < t_max(s_dim) ? i : s_dim;
      }
      rayIdx(s_dim) += step(s_dim);
      t_max(s_dim) += delta_t(s_dim);
    }
    return true;
  }

  bool rayValid(const Eigen::Vector3i& idx0, const Eigen::Vector3i& idx1) 
  {
    Eigen::Vector3i d_idx = idx1 - idx0;
    Eigen::Vector3i step = d_idx.array().sign().cast<int>();
    Eigen::Vector3d delta_t;
    for (int i = 0; i < 3; ++i) 
    {
      delta_t(i) = d_idx(i) == 0 ? std::numeric_limits<double>::max() : 1.0 / std::fabs(d_idx(i));
    }
    Eigen::Vector3d t_max(0.5, 0.5, 0.5);
    t_max = t_max.cwiseProduct(delta_t);
    Eigen::Vector3i rayIdx = idx0;
    while ((rayIdx - idx1).squaredNorm() > 1) 
    {
      if (sdfMapPtr_ -> isOccupied(rayIdx)) 
      {
        return false;
      }
      
      int s_dim = 0;
      for (int i = 1; i < 3; ++i) {
        s_dim = t_max(i) < t_max(s_dim) ? i : s_dim;
      }
      rayIdx(s_dim) += step(s_dim);
      t_max(s_dim) += delta_t(s_dim);
    }
    return true;
  };

  inline bool checkLineValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1, double max_dist = 100) 
  { 
      if (!sdfMapPtr_ ->isInMap(p0) || !sdfMapPtr_ ->isInMap(p1))
      {
          ROS_INFO_THROTTLE(1.0, "CheckLineValid function: Point not in map");
          return false;
      }
      
      if ((p0 - p1).norm() > max_dist)
      {   
          return false;
      }
      
      std::vector<Eigen::Vector3i> castedPointsIndex;
      raycast::RayCaster(sdfMapPtr_ ->pos2idx(p0), sdfMapPtr_ ->pos2idx(p1), castedPointsIndex);

      for (auto& pointIndex : castedPointsIndex)
      {   
          Eigen::Vector3d castedPoint = sdfMapPtr_ -> idx2pos(pointIndex);
          if (sdfMapPtr_ -> isOccupied(castedPoint))
          {
              return false;
          }
      }
      return true;
  }

  inline bool densifyPoint(std::vector<Eigen::Vector3d>& wayPts)
  { 
    std::vector<Eigen::Vector3d> tempWayPts = wayPts;
    wayPts.clear();

    wayPts.push_back(tempWayPts.front());
    std::vector<Eigen::Vector3i> idx_path;
    Eigen::Vector3i start_idx = sdfMapPtr_ -> pos2idx (tempWayPts.front());
    
    for (size_t i = 1; i < tempWayPts.size(); i++)
    { 
      Eigen::Vector3i end_idx = sdfMapPtr_ -> pos2idx (tempWayPts[i]);
      idx_path.clear();
      if (!findVisiblePath(start_idx, end_idx, idx_path))      
      
      {   
          return false;                                        
      }

      for (const auto& idx : idx_path)                         
      {
          wayPts.push_back(sdfMapPtr_ -> idx2pos(idx));
      }
      start_idx = idx_path.back();
    }
    return true;
  } 

  inline bool findVisiblePath(const Eigen::Vector3i& start_idx,
                              const Eigen::Vector3i& end_idx,
                              std::vector<Eigen::Vector3i>& idx_path) 
  { 
    ros::Time t_init = ros::Time::now();
    auto stopCondition = [&](const NodePtr& ptr) -> bool 
    {
      return ptr-> h < tolerance_d_ / sdfMapPtr_ -> getResolution() && checkLineValid(sdfMapPtr_ ->idx2pos(start_idx),
                                                                                      sdfMapPtr_ ->idx2pos(end_idx));
    };

    auto calulateHeuristic = [&](const NodePtr& ptr) 
    {
      Eigen::Vector3i dp = end_idx - ptr->idx;
      double dx = dp.x();
      double dy = dp.y();
      double dz = dp.z();
      ptr -> h = fabs(dx) + fabs(dy) + abs(dz);
      double dx0 = (start_idx - end_idx).x();
      double dy0 = (start_idx - end_idx).y();
      double cross = fabs(dx * dy0 - dy * dx0) + abs(dz);
      ptr -> h += 0.001 * cross;
    };

    
    std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator> open_set;
    std::vector<std::pair<Eigen::Vector3i, double>> neighbors;
    
    for (int i = 0; i < 3; ++i) 
    {
      Eigen::Vector3i neighbor(0, 0, 0);
      neighbor[i] = 1;
      neighbors.emplace_back(neighbor, 1);
      neighbor[i] = -1;
      neighbors.emplace_back(neighbor, 1);
    }

    bool ret = false;
    NodePtr curPtr = visit(start_idx);
    
    if (!curPtr->valid) 
    {
      visited_nodes_.clear();
      std::cout << "start postition invalid!" << std::endl;
      return false;
    }
    curPtr->parent = nullptr;
    curPtr->g = 0;
    calulateHeuristic(curPtr);
    curPtr->state = CLOSE;

    double t_cost = (ros::Time::now() - t_init).toSec();
    if (t_cost > MAX_DURATION) 
    {
      std::cout << "[env] search costs more than " << MAX_DURATION << "s!" << std::endl;
    }

    while (visited_nodes_.size() < MAX_MEMORY && t_cost <= MAX_DURATION) 
    {
      for (const auto& neighbor : neighbors) 
      {
        auto neighbor_idx = curPtr->idx + neighbor.first;
        auto neighbor_dist = neighbor.second;
        NodePtr neighborPtr = visit(neighbor_idx);
        if (neighborPtr->state == CLOSE) 
        {
          continue;
        }
        if (neighborPtr->state == OPEN) 
        {
          
          if (neighborPtr->g > curPtr->g + neighbor_dist) 
          {
            neighborPtr->parent = curPtr;
            neighborPtr->g = curPtr->g + neighbor_dist;
          }
          continue;
        }
        if (neighborPtr->state == UNVISITED) 
        {
          if (neighborPtr->valid) 
          {
            neighborPtr->parent = curPtr;
            neighborPtr->state = OPEN;
            neighborPtr->g = curPtr->g + neighbor_dist;
            calulateHeuristic(neighborPtr);
            open_set.push(neighborPtr);
          }
        }
      }  
      if (open_set.empty()) 
      {
        
        std::cout << "[env] no way!" << std::endl;
        break;
      }

      curPtr = open_set.top();
      open_set.pop();
      curPtr->state = CLOSE;
      if (stopCondition(curPtr)) 
      {
        ret = true;
        break;
      }
      if (visited_nodes_.size() == MAX_MEMORY) 
      {
        std::cout << "[env] out of memory!" << std::endl;
      }
    }
    if (ret) 
    {
      for (NodePtr ptr = curPtr; ptr != nullptr; ptr = ptr->parent) 
      {
        idx_path.push_back(ptr->idx);
      }
      
      std::reverse(idx_path.begin(), idx_path.end());
    }
    visited_nodes_.clear();
    return ret;
  }

  inline bool findVisiblePath(const Eigen::Vector3d& start_p,
                              const std::vector<Eigen::Vector3d>& targets,
                              std::vector<Eigen::Vector3d>& way_pts,  
                              std::vector<Eigen::Vector3d>& path)     
  {
    t_start_ = ros::Time::now();
    Eigen::Vector3i start_idx = sdfMapPtr_ -> pos2idx(start_p);
    std::vector<Eigen::Vector3i> idx_path;
    path.push_back(start_p);
    for (const auto& target : targets) 
    {
      Eigen::Vector3i end_idx = sdfMapPtr_ -> pos2idx(target);
      idx_path.clear();
      if (!findVisiblePath(start_idx, end_idx, idx_path))      
      {
          return false;                                        
      }

      start_idx = idx_path.back();
      for (const auto& idx : idx_path)                         
      {
          path.push_back(sdfMapPtr_ -> idx2pos(idx));
      }
      way_pts.push_back(sdfMapPtr_ -> idx2pos(start_idx));
    }
    return true;
  }

  inline bool astar_search(const Eigen::Vector3i& start_idx,
                            const Eigen::Vector3i& end_idx,
                            std::vector<Eigen::Vector3i>& idx_path) 
  {
    auto stopCondition = [&](const NodePtr& ptr) -> bool 
    {
      return ptr-> h < tolerance_d_ / sdfMapPtr_ -> getResolution();
    };

    auto calulateHeuristic = [&](const NodePtr& ptr) 
    {
      Eigen::Vector3i dp = end_idx - ptr->idx;
      int dx = dp.x();
      int dy = dp.y();
      int dz = dp.z();
      ptr -> h = abs(dx) + abs(dy) + abs(dz);
      double dx0 = (start_idx - end_idx).x();
      double dy0 = (start_idx - end_idx).y();
      double cross = fabs(dx * dy0 - dy * dx0) + abs(dz);
      ptr -> h += 0.001 * cross;
    };

    std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator> open_set;
    std::vector<std::pair<Eigen::Vector3i, double>> neighbors;
    
    for (int i = 0; i < 3; ++i) 
    {
      Eigen::Vector3i neighbor(0, 0, 0);
      neighbor[i] = 1;
      neighbors.emplace_back(neighbor, 1);
      neighbor[i] = -1;
      neighbors.emplace_back(neighbor, 1);
    }

    bool ret = false;
    NodePtr curPtr = visit(start_idx);
    
    if (!curPtr->valid) 
    {
      visited_nodes_.clear();
      std::cout << "start postition invalid!" << std::endl;
      return false;
    }
    curPtr -> parent = nullptr;
    curPtr -> g = 0;
    calulateHeuristic(curPtr);
    curPtr -> state = CLOSE;

    while (visited_nodes_.size() < MAX_MEMORY) 
    {
      for (const auto& neighbor : neighbors) 
      { 
        
        auto neighbor_idx = curPtr->idx + neighbor.first;
        auto neighbor_dist = neighbor.second;
        NodePtr neighborPtr = visit(neighbor_idx);        
        if (neighborPtr->state == CLOSE) 
        {
          continue;
        }

        if (neighborPtr->state == OPEN) 
        {
          if (neighborPtr->g > curPtr->g + neighbor_dist) 
          {
            neighborPtr->parent = curPtr;
            neighborPtr->g = curPtr->g + neighbor_dist;
          }
          continue;
        }

        if (neighborPtr->state == UNVISITED) 
        {
          if (neighborPtr->valid) 
          {
            neighborPtr->parent = curPtr;
            neighborPtr->state = OPEN;
            neighborPtr->g = curPtr->g + neighbor_dist;
            calulateHeuristic(neighborPtr);
            open_set.push(neighborPtr);
          }
        }
      }  
      if (open_set.empty()) 
      {
        
        std::cout << "[astar search] no way!" << std::endl;
        break;
      }
      curPtr = open_set.top();
      open_set.pop();
      curPtr->state = CLOSE;
      if (stopCondition(curPtr)) 
      {
        ret = true;
        break;
      }
      if (visited_nodes_.size() == MAX_MEMORY) 
      {
        std::cout << "[astar search] out of memory!" << std::endl;
      }
    }

    if (ret) 
    {
      for (NodePtr ptr = curPtr; ptr != nullptr; ptr = ptr->parent) 
      {
        idx_path.push_back(ptr->idx);
      }
      
      std::reverse(idx_path.begin(), idx_path.end());
    }
    visited_nodes_.clear();
    return ret;
  }

  inline bool astar_search(const Eigen::Vector3d& start_p,
                            const Eigen::Vector3d& end_p,
                            std::vector<Eigen::Vector3d>& path) {
    Eigen::Vector3i start_idx = sdfMapPtr_ -> pos2idx(start_p);
    Eigen::Vector3i end_idx = sdfMapPtr_ -> pos2idx(end_p);
    std::vector<Eigen::Vector3i> idx_path;
    bool ret = astar_search(start_idx, end_idx, idx_path);
    path.clear();
    for (const auto& id : idx_path) {
      path.push_back(sdfMapPtr_ -> idx2pos(id));
    }
    return ret;
  }

  inline void visible_pair(const Eigen::Vector3d& center,
                            Eigen::Vector3d& seed,
                            Eigen::Vector3d& visible_p,
                            double& theta) 
  {
    Eigen::Vector3d dp = seed - center;
    double theta0 = atan2(dp.y(), dp.x());
    double d_theta = sdfMapPtr_ -> getResolution() / desired_dist_ / 2;   
    double t_l, t_r;
    
    for (t_l = theta0 - d_theta; t_l > theta0 - M_PI; t_l -= d_theta) {  
      Eigen::Vector3d p = center;
      p.x() += desired_dist_ * cos(t_l);
      p.y() += desired_dist_ * sin(t_l);
      if (!checkRayValid(p, center)) {
        t_l += d_theta;
        break;
      }
    }
    for (t_r = theta0 + d_theta; t_r < theta0 + M_PI; t_r += d_theta) {
      Eigen::Vector3d p = center;
      p.x() += desired_dist_ * cos(t_r);
      p.y() += desired_dist_ * sin(t_r);
      if (!checkRayValid(p, center)) {
        t_r -= d_theta;
        break;
      }
    }

    double theta_v = (t_l + t_r) / 2;
    visible_p = center;
    visible_p.x() += desired_dist_ * cos(theta_v);
    visible_p.y() += desired_dist_ * sin(theta_v);
    theta = (t_r - t_l) / 2;

    double theta_c = theta < theta_clearance_ ? theta : theta_clearance_;
    if (theta0 - t_l < theta_c) { 
      seed = center;
      seed.x() += desired_dist_ * cos(t_l + theta_c);
      seed.y() += desired_dist_ * sin(t_l + theta_c);
    } else if (t_r - theta0 < theta_c) {
      seed = center;
      seed.x() += desired_dist_ * cos(t_r - theta_c);
      seed.y() += desired_dist_ * sin(t_r - theta_c);
    }
    return;
  }

  inline void generate_visible_regions(const std::vector<Eigen::Vector3d>& targets,
                                        std::vector<Eigen::Vector3d>& seeds,
                                        std::vector<Eigen::Vector3d>& visible_ps,
                                        std::vector<double>& thetas) 
  {
    assert(targets.size() == seeds.size());  
    visible_ps.clear();
    thetas.clear();
    Eigen::Vector3d visible_p;
    double theta = 0;
    int M = targets.size();
    for (int i = 0; i < M; ++i) 
    {
      visible_pair(targets[i], seeds[i], visible_p, theta);
      visible_ps.push_back(visible_p);
      thetas.push_back(theta);
    }
    return;
  }

  inline bool short_astar(const Eigen::Vector3d& start_p,
                          const Eigen::Vector3d& end_p,
                          std::vector<Eigen::Vector3d>& path) 
  {
    Eigen::Vector3i start_idx = sdfMapPtr_ -> pos2idx(start_p);
    Eigen::Vector3i end_idx = sdfMapPtr_ -> pos2idx(end_p);
    if (start_idx == end_idx) {
      path.clear();
      path.push_back(start_p);
      path.push_back(end_p);
      return true;
    }
    auto stopCondition = [&](const NodePtr& ptr) -> bool 
    {
      return ptr->idx == end_idx;
    };
    auto calulateHeuristic = [&](const NodePtr& ptr) 
    {
      Eigen::Vector3i dp = end_idx - ptr->idx;
      int dx = dp.x();
      int dy = dp.y();
      int dz = dp.z();
      ptr->h = abs(dx) + abs(dy) + abs(dz);
      double dx0 = (start_idx - end_idx).x();
      double dy0 = (start_idx - end_idx).y();
      double cross = fabs(dx * dy0 - dy * dx0) + abs(dz);
      ptr->h += 0.001 * cross;
    };
    
    std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator> open_set;
    std::vector<std::pair<Eigen::Vector3i, double>> neighbors;
    
    for (int i = 0; i < 3; ++i) 
    {
      Eigen::Vector3i neighbor(0, 0, 0);
      neighbor[i] = 1;
      neighbors.emplace_back(neighbor, 1);
      neighbor[i] = -1;
      neighbors.emplace_back(neighbor, 1);
    }
    bool ret = false;
    NodePtr curPtr = visit(start_idx);
    
    if (!curPtr->valid) 
    {
      visited_nodes_.clear();
      std::cout << "[short astar]start postition invalid!" << std::endl;
      return false;
    }
    curPtr->parent = nullptr;
    curPtr->g = 0;
    calulateHeuristic(curPtr);
    curPtr->state = CLOSE;

    while (visited_nodes_.size() < MAX_MEMORY) 
    {
      for (const auto& neighbor : neighbors) 
      {
        auto neighbor_idx = curPtr->idx + neighbor.first;
        auto neighbor_dist = neighbor.second;
        NodePtr neighborPtr = visit(neighbor_idx);
        if (neighborPtr->state == CLOSE) 
        {
          continue;
        }
        if (neighborPtr->state == OPEN) 
        {
          
          
          if (neighborPtr->g > curPtr->g + neighbor_dist) 
          {
            neighborPtr->parent = curPtr;
            neighborPtr->g = curPtr->g + neighbor_dist;
          }
          continue;
        }
        if (neighborPtr->state == UNVISITED) 
        {
          if (neighborPtr->valid) 
          {
            neighborPtr->parent = curPtr;
            neighborPtr->state = OPEN;
            neighborPtr->g = curPtr->g + neighbor_dist;
            calulateHeuristic(neighborPtr);
            open_set.push(neighborPtr);
          }
        }
      }  
      if (open_set.empty()) 
      {
        
        std::cout << "[short astar] no way!" << std::endl;
        break;
      }
      curPtr = open_set.top();
      open_set.pop();
      curPtr->state = CLOSE;
      if (stopCondition(curPtr)) 
      {
        ret = true;
        break;
      }
      if (visited_nodes_.size() == MAX_MEMORY) 
      {
        std::cout << "[short astar] out of memory!" << std::endl;
      }
    }
    if (ret) 
    {
      for (NodePtr ptr = curPtr->parent; ptr->parent != nullptr; ptr = ptr->parent) 
      {
        path.push_back(sdfMapPtr_ -> idx2pos(ptr->idx));
      }
      std::reverse(path.begin(), path.end());
    }
    visited_nodes_.clear();
    return ret;
  }

  inline void pts2path(const std::vector<Eigen::Vector3d>& wayPts, std::vector<Eigen::Vector3d>& path) 
  {
    path.clear();
    path.push_back(wayPts.front());
    int M = wayPts.size();
    std::vector<Eigen::Vector3d> short_path;
    for (int i = 0; i < M - 1; ++i) 
    {
      const Eigen::Vector3d& p0 = path.back();
      const Eigen::Vector3d& p1 = wayPts[i + 1];
      if (sdfMapPtr_ -> pos2idx(p0) == sdfMapPtr_ -> pos2idx(p1)) 
      {
        continue;
      }
      if (!checkRayValid(p0, p1, 1.5)) 
      {
        short_path.clear();
        short_astar(p0, p1, short_path);
        for (const auto& p : short_path) 
        {
          path.push_back(p);
        }
      }
      path.push_back(p1);
    }

    if (path.size() < 2) 
    {
      Eigen::Vector3d p = path.front();
      p.z() += 0.1;
      path.push_back(p);
    }
  }

};

}
  