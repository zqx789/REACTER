#pragma once

#include <ros/ros.h>
#include <Eigen/Core>
#include <queue>
#include "voxel_map.hpp"

namespace prediction {

struct Node {
  Eigen::Vector3d p, v, a;
  double t;                     
  double score;                 
  double h;                     
  Node* parent = nullptr;
};
typedef Node* NodePtr;

class NodeComparator {
 public:
  bool operator()(NodePtr& lhs, NodePtr& rhs) {
    return lhs->score + lhs->h > rhs->score + rhs->h;
  }
};

struct Predict {
 private:
  static constexpr int MAX_MEMORY = 1 << 22;
  
  double dt;
  double pre_dur;
  double rho_a;
  double car_z, vmax;
  voxel_map::VoxelMap voxelMap;
  NodePtr data[MAX_MEMORY];
  int stack_top;

  inline bool isValid(const Eigen::Vector3d& p, const Eigen::Vector3d& v) const {
    return (v.norm() < vmax) && (voxelMap.query(p) == voxel_map::Unoccupied);
  }

 public:
  inline Predict(ros::NodeHandle& nh) {
    nh.param("tracking_dur", pre_dur, 3.0);    
    nh.param("tracking_dt", dt, 0.3);          
    nh.param("prediction/rho_a", rho_a, 1.0);
    nh.param("prediction/vmax", vmax, 4.0);
    for (int i = 0; i < MAX_MEMORY; ++i) {
      data[i] = new Node;
    }
  }

  inline void setMap(const voxel_map::VoxelMap& _map) {
    voxelMap = _map;
    
  }

  
  
  inline bool predict(const Eigen::Vector3d& target_p,
                      const Eigen::Vector3d& target_v,
                      const Eigen::Vector3d& target_a,
                      std::vector<Eigen::Vector3d>& target_predcit,   
                      const double& max_time = 0.1) {

    
    auto score = [&](const NodePtr& ptr) -> double {   
      return rho_a * ptr->a.norm();                    
    };

    
    Eigen::Vector3d end_p = target_p + target_v * pre_dur + target_a * pre_dur * pre_dur / 2;   
    auto calH = [&](const NodePtr& ptr) -> double {          
      return 0.001 * (ptr->p - end_p).norm();
    };

    ros::Time t_start = ros::Time::now();
    std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator> open_set;

    Eigen::Vector3d input(0, 0, 0);

    stack_top = 0;
    NodePtr curPtr = data[stack_top++];
    curPtr->p = target_p;
    curPtr->v = target_v;
    curPtr->a.setZero();
    curPtr->parent = nullptr;
    curPtr->score = 0;
    curPtr->h = 0;
    curPtr->t = 0;
    double dt2_2 = dt * dt / 2;                   

    while (curPtr->t < pre_dur) {                 
      for (input.x() = -3; input.x() <= 3; input.x() += 3)
        for (input.y() = -3; input.y() <= 3; input.y() += 3) {
          Eigen::Vector3d p = curPtr->p + curPtr->v * dt + input * dt2_2;   
          Eigen::Vector3d v = curPtr->v + input * dt;            
          if (!isValid(p, v)) {
            continue;
          }
          if (stack_top == MAX_MEMORY) {
            std::cout << "[prediction] out of memory!" << std::endl;
            return false;
          }
          double t_cost = (ros::Time::now() - t_start).toSec();
          if (t_cost > max_time) {
            std::cout << "[prediction] too slow!" << std::endl;
            return false;
          }
          
          NodePtr ptr = data[stack_top++]; 
          ptr->p = p;                      
          ptr->v = v;
          ptr->a = input;                  
          ptr->parent = curPtr;
          ptr->t = curPtr->t + dt;
          ptr->score = curPtr->score + score(ptr);    
          ptr->h = calH(ptr);
          open_set.push(ptr);
          
        }
      if (open_set.empty()) {
        std::cout << "[prediction] no way!" << std::endl;
        return false;
      }
      curPtr = open_set.top();
      open_set.pop();
    }
    target_predcit.clear();
    while (curPtr != nullptr) {
      target_predcit.push_back(curPtr->p);       
      curPtr = curPtr->parent;
    }
    std::reverse(target_predcit.begin(), target_predcit.end());
    return true;
  }
};

}  
