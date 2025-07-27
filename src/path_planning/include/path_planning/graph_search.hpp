#ifndef _GRAPH_SEARCH_H_
#define _GRAPH_SEARCH_H_

#include <Eigen/Eigen>
#include <vector>
#include <algorithm>
#include <iostream>
#include <nav_msgs/Path.h>
#include <std_msgs/Empty.h>
#include <atomic>
#include <cstddef>  
#include <queue>
#include <limits>
#include <memory>
#include <cmath>
#include <unordered_map>

#include "uav_utils/rotation_conversions.hpp"
#include "uav_utils/raycaster.hpp"

namespace path_planning
{

class Node
{
public:
    typedef std::shared_ptr<Node> NodePtr;

private:
    int layer_;
    Eigen::Vector3d pos_;
    double node_cost_;
    std::vector<std::pair<NodePtr, double>> edges_;    

public:
    Node(const Eigen::Vector3d& point, const int layer) 
        : pos_(point), layer_(layer), node_cost_(0.0) {}
    ~Node() = default;

    inline void setNodeCost(double cost) 
    {
        node_cost_ = cost;
    }

    inline int getLayer() const 
    {
        return layer_;
    }

    inline double getNodeCost() const 
    {
        return node_cost_;
    }

    inline const std::vector<std::pair<NodePtr, double>>& getEdges() const 
    {
        return edges_;
    }

    
    void addEdge(const NodePtr& prev_node, double edge_cost) 
    {
        edges_.emplace_back(prev_node, edge_cost);
    }

    
    inline const Eigen::Vector3d& getPosition() const 
    {
        return pos_; 
    }
};

class GraphSearch
{
private:
    double omegaOccl,        
           omegaDist,        
           omegaYaw,         
           omegaTopo;        
    double constrAngle;                                     
    int occlCheckNum;                                       
    double hFOV, vFOV;

    std::vector<Eigen::Vector3d> predict_pts_;              
    std::shared_ptr<plan_env::SDFMap> sdf_map_;             
    std::vector<std::vector<Node::NodePtr>> graph_nodes_;

public:
    GraphSearch(const ros::NodeHandle& nh, const std::shared_ptr<plan_env::SDFMap>& sdf_map): sdf_map_(sdf_map)
    {   
        nh.getParam("/path_planning/ConstrAngle", constrAngle);
        nh.getParam("/path_planning/OcclCheckNum", occlCheckNum);
        nh.getParam("/path_planning/OmegaDist", omegaDist);                
        nh.getParam("/path_planning/OmegaYaw", omegaYaw);
        nh.getParam("/path_planning/OmegaTopo", omegaTopo);
        nh.getParam("/path_planning/OmegaOccl", omegaOccl);
        nh.getParam("/path_planning/HFOV", hFOV);
        nh.getParam("/path_planning/VFOV", vFOV);
    }

    ~GraphSearch() = default;

    
    inline Node::NodePtr addGraphNode(const Eigen::Vector3d& pos, int layer) 
    {
        auto new_node = std::make_shared<Node>(pos, layer);
        
        if (layer >= static_cast<int>(graph_nodes_.size())) 
        {
            graph_nodes_.resize(layer + 1);
        }
        graph_nodes_[layer].push_back(new_node);
        return new_node;  
    }

    inline void addGraphEdge(const Node::NodePtr& cur_node,
                             const Node::NodePtr& pre_node)
    {   
        double distCost, yawCost, topoCost;

        int cur_layer = cur_node ->getLayer();
        int pre_layer = pre_node ->getLayer();
        Eigen::Vector3d cur_pos = cur_node -> getPosition();
        Eigen::Vector3d pre_pos = pre_node -> getPosition();

        Eigen::Vector3d viewpts_vec = cur_pos - pre_pos;                                     
        Eigen::Vector3d predpts_vec = predict_pts_[cur_layer] - predict_pts_[pre_layer];     

        if (!checkLineValid(pre_pos, cur_pos))    
        {   
            return;
        }

        double constrDist = (predict_pts_[cur_layer] - predict_pts_[pre_layer]).norm();    
        
        distCost = std::fabs((cur_pos - pre_pos).norm());

        yawCost = calculateYawChange(cur_pos,
                                     predict_pts_[cur_layer],
                                     pre_pos,
                                     predict_pts_[pre_layer]);
        topoCost = anglePenalty(viewpts_vec, predpts_vec);
        double totalCost = omegaYaw * yawCost + omegaDist * distCost + omegaTopo * topoCost;

        cur_node -> addEdge(pre_node, totalCost);
    }

    inline double computeNodeCost(const Node::NodePtr& cur_node)    
    {   
        
        Eigen::Vector3d cur_pos = cur_node ->getPosition();
        Eigen::Vector3d cur_predict = predict_pts_[cur_node ->getLayer()];

        double occlu_metric = 0.0; 
        double tan_angleH = tan(hFOV * M_PI / (2.0 * 180.0));
        double tan_angleV = tan(vFOV * M_PI / (2.0 * 180.0));
        double fov_angle = std::max(tan_angleH, tan_angleV);

        for (int i = 1; i <= occlCheckNum; ++i) 
        {
            double t = static_cast<double>(i) / occlCheckNum;
            Eigen::Vector3d point = (1.0 - t) * cur_pos + t * cur_predict;

            double distance = point.norm(); 
            double fov_distance = distance * fov_angle;
            double obs_dist = sdf_map_->getDistance(point);
            
            
            if (obs_dist == -1.0 || std::fabs(obs_dist) > fov_distance)
            {
                obs_dist = fov_distance;
            }

            double temp_occlusion = 1.0 - (obs_dist / fov_distance);
            occlu_metric = std::max(occlu_metric, temp_occlusion); 
        }

        ROS_DEBUG_STREAM("occlu_metric is " << occlu_metric);
        return omegaOccl * occlu_metric;
    }
 
    inline bool createGraph(const std::vector<Eigen::Vector3d>& prediction_pts,                
                            const std::vector<std::vector<Eigen::Vector3d>>& sampling_viewpts) 
    {   
        predict_pts_.clear();
        predict_pts_ = prediction_pts;
        graph_nodes_.clear();

        if (prediction_pts.size() != sampling_viewpts.size())              
        {
            ROS_ERROR("The size of prediction_pts does not match the size of sampling_viewpts.");
            return false;  
        }

        Eigen::Vector3d cur_drone_pos = sampling_viewpts.front().front();
        Node::NodePtr root_node = addGraphNode(cur_drone_pos, 0);          
        root_node -> setNodeCost(0.0);                                     

        
        for (size_t layer = 1; layer < sampling_viewpts.size(); layer++) 
        {   
            
            for (const auto& pos : sampling_viewpts[layer]) 
            {   
                
                Node::NodePtr new_node = addGraphNode(pos, layer);
                
                double nodecost = 1.0;
                new_node -> setNodeCost(nodecost);

                
                const auto& prev_layer_nodes = graph_nodes_[layer - 1];  
                for (const auto& prev_node : prev_layer_nodes) 
                {   
                    addGraphEdge(new_node, prev_node);
                }
            }
        }

        ROS_INFO_THROTTLE(1.0, "Total graph layer is %d:", graph_nodes_.size());
        return true;
    }       

    double calculateYawChange(const Eigen::Vector3d& p1_start, 
                              const Eigen::Vector3d& p1_end,
                              const Eigen::Vector3d& p2_start, 
                              const Eigen::Vector3d& p2_end) const
    {   
        
        auto clamp = [](double value, double min_val, double max_val) -> double 
        {
            return (value < min_val) ? min_val : (value > max_val) ? max_val : value;
        };

        
        Eigen::Vector3d v1 = p1_end - p1_start;
        Eigen::Vector3d v2 = p2_end - p2_start;

        
        Eigen::Vector3d v1_xy(v1.x(), v1.y(), 0.0);
        Eigen::Vector3d v2_xy(v2.x(), v2.y(), 0.0);

        
        double dot_product = v1_xy.dot(v2_xy);
        double norm_v1 = v1_xy.norm();
        double norm_v2 = v2_xy.norm();

        
        if (norm_v1 == 0.0 || norm_v2 == 0.0) 
        {
            return 0.0; 
        }

        double cos_theta = clamp(dot_product / (norm_v1 * norm_v2), -1.0, 1.0);
        double angle_rad = std::acos(cos_theta); 
        return angle_rad * (180.0 / M_PI); 
    }

    double calweight(int layer) const
    {
        
        double weight = 1.0;
        if (weight < 0.0) 
        {
            ROS_ERROR("weight should not be negative, too much layer.");
            return 0.0; 
        }
        return weight;
    }

    inline std::vector<Eigen::Vector3d> calOptPath() 
    {
        int num_layers = static_cast<int>(graph_nodes_.size());
        if (num_layers == 0) return {}; 

        
        std::vector<double> weights(num_layers);
        for (int layer = 0; layer < num_layers; ++layer) 
        {
            weights[layer] = calweight(layer);
        }

        std::vector<std::vector<double>> min_cost(num_layers, std::vector<double>(0, std::numeric_limits<double>::infinity()));
        std::vector<std::vector<Node::NodePtr>> prev_nodes(num_layers, std::vector<Node::NodePtr>(0, nullptr));
        for (int layer = 0; layer < num_layers; ++layer) 
        {
            size_t layer_size = graph_nodes_[layer].size();
            min_cost[layer].assign(layer_size, std::numeric_limits<double>::infinity());
            prev_nodes[layer].assign(layer_size, nullptr);
        }

        const auto& first_layer = graph_nodes_[0];
        for (size_t i = 0; i < first_layer.size(); ++i) 
        {
            min_cost[0][i] = first_layer[i] -> getNodeCost() * weights[0];
        }

        std::vector<std::unordered_map<const Node*, size_t>> node_to_idx_maps(num_layers);
        for (int layer = 0; layer < num_layers; ++layer) 
        {
            const auto& layer_nodes = graph_nodes_[layer];
            for (size_t idx = 0; idx < layer_nodes.size(); ++idx) 
            {
                node_to_idx_maps[layer][layer_nodes[idx].get()] = idx;
            }
        }
        
        for (int layer = 1; layer < num_layers; ++layer) 
        {
            const auto& current_layer_nodes = graph_nodes_[layer];
            const auto& prev_layer_nodes = graph_nodes_[layer - 1];
            double current_weight = weights[layer];
            double prev_weight = weights[layer - 1];
            
            for (size_t curr_idx = 0; curr_idx < current_layer_nodes.size(); ++curr_idx) 
            {
                const auto& curr_node = current_layer_nodes[curr_idx];               
                double curr_node_cost = curr_node-> getNodeCost() * current_weight;  
                for (const auto& edge : curr_node -> getEdges())    
                {
                    Node::NodePtr prev_edge_node = edge.first;
                    double edge_cost = edge.second;
                    auto it = node_to_idx_maps[layer - 1].find(prev_edge_node.get());
                    if (it == node_to_idx_maps[layer - 1].end()) continue;  
                    size_t prev_idx = it->second;
                    double weighted_edge_cost = edge_cost * prev_weight;
                    double new_cost = min_cost[layer - 1][prev_idx] + weighted_edge_cost + curr_node_cost;
                    if (new_cost < min_cost[layer][curr_idx]) 
                    {
                        min_cost[layer][curr_idx] = new_cost;
                        prev_nodes[layer][curr_idx] = prev_edge_node;
                    }
                }
            }
        }

        std::vector<Eigen::Vector3d> opt_path;  
        double min_final_cost = std::numeric_limits<double>::infinity();
        int best_final_idx = -1;

        const auto& last_layer_min_cost = min_cost[num_layers - 1];
        for (size_t i = 0; i < last_layer_min_cost.size(); ++i) 
        {
            if (last_layer_min_cost[i] < min_final_cost) 
            {
                min_final_cost = last_layer_min_cost[i];
                best_final_idx = static_cast<int>(i);
            }
        }

        if (best_final_idx == -1) 
        {
            ROS_ERROR("No valid path found.");
            return {};
        }

        Node::NodePtr current_node = graph_nodes_[num_layers - 1][best_final_idx];
        int current_best_idx = best_final_idx;

        for (int layer = num_layers - 1; layer >= 0; --layer) 
        {
            opt_path.emplace_back(current_node->getPosition());  

            if (layer > 0) 
            {
                Node::NodePtr prev_node_ptr = prev_nodes[layer][current_best_idx];

                
                double edge_cost_to_prev = 0.0;
                for (const auto& edge : current_node->getEdges()) 
                {
                    if (edge.first == prev_node_ptr) 
                    {
                        edge_cost_to_prev = edge.second;
                        
                        
                        break;
                    }
                }

                current_node = prev_node_ptr;
                auto it = node_to_idx_maps[layer - 1].find(current_node.get());
                if (it != node_to_idx_maps[layer - 1].end()) 
                {
                    current_best_idx = static_cast<int>(it->second);
                }
                else 
                {
                    ROS_ERROR("Previous node not found in mapping.");
                    break;
                }
            }
        }

        std::reverse(opt_path.begin(), opt_path.end());
        return opt_path;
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
 
    inline double anglePenalty(const Eigen::Vector3d& v1, 
                               const Eigen::Vector3d& v2) 
    {
        
        auto toRadians = [](double degrees) { return degrees * M_PI / 180.0; };        
        double angleConstrainRadians = toRadians(constrAngle);
        double dotProduct = v1.dot(v2); 
        double normProduct = v1.norm() * v2.norm(); 
        double cosineTheta = dotProduct / normProduct;         
        auto clamp = [](double value, double low, double high) -> double {
            return (value < low) ? low : (value > high ? high : value);
        };
        
        cosineTheta = clamp(cosineTheta, -1.0, 1.0);
        double angleRadians = std::acos(cosineTheta);
        
        if (angleRadians <= angleConstrainRadians) 
        {
            return 0.0; 
        }
        return omegaTopo * (angleRadians - angleConstrainRadians);
    }

};

} 

#endif 
