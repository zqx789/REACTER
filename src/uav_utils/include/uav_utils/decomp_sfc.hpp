#ifndef DECOMP_SFC_HPP
#define DECOMP_SFC_HPP

#include <ros/ros.h>
#include "decomp_ros_utils/data_ros_utils.h"
#include "decomp_util/ellipsoid_decomp.h"
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud_conversion.h>

#include <Eigen/Core>
#include <memory>
#include <queue>
#include <uav_utils/geo_utils.hpp>
#include <unordered_map>
#include <plan_env/sdf_map.h>
#include <vector>
#include "uav_utils/raycaster.hpp"

namespace decomp_sfc
{   

class decompSFC
{
private:
    ros::Publisher hPolyPub_;
    shared_ptr<plan_env::SDFMap> sdfPtr_; 

public:
  decompSFC(ros::NodeHandle& nh, shared_ptr<plan_env::SDFMap>& sdfPtr) : sdfPtr_ (sdfPtr)
  {
      hPolyPub_ = nh.advertise<decomp_ros_msgs::PolyhedronArray>("polyhedra", 10);
  }
  ~decompSFC(){}

  bool inline checkRayValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1, double max_dist) const; 
  bool inline checkRayValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1) const; 
  void compressPoly(Polyhedron3D& poly, double dx); 
  void compressPoly(Eigen::MatrixXd& poly, double dx); 
  void getPointCloudAroundLine(const vec_Vec3f& line,
                               const int maxWidth,
                               vec_Vec3f& pc); 
  bool filterCorridor(std::vector<Eigen::MatrixXd>& hPolys);
  void refinePath(std::vector<Eigen::Vector3d>& path, double max_dist); 

  bool generateSFC(const std::vector<Eigen::Vector3d>& path,      
                   const double max_dist,                         
                   const double bbox_width,                       
                   std::vector<Eigen::MatrixXd>& hPolys);         

  void visCorridor(const vec_E<Polyhedron3D>& polyhedra);
  void visCorridor(const std::vector<Eigen::MatrixXd>& hPolys);
  bool rayValid(const Eigen::Vector3i& idx0, const Eigen::Vector3i& idx1);
  
  
  int signum(int x);
  double intbound(double s, double ds);
  void rayCast(const Eigen::Vector3d& start, 
               const Eigen::Vector3d& end, 
               std::vector<Eigen::Vector3d>& output);
  bool checkLineValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1, double max_dist); 

  void convertPolyhedrons(const std::vector<Eigen::MatrixXd>& hPolys, 
                                 std::vector<Eigen::MatrixX4d>& newhPolys); 
};

bool inline decompSFC::checkRayValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1, double max_dist) const
{
  Eigen::Vector3d dp = p1 - p0;
  double dist = dp.norm();
  if (dist > max_dist) 
  {
    return false;
  }

  Eigen::Vector3i idx0, idx1;
  sdfPtr_ -> posToIndex(p0, idx0);
  sdfPtr_ -> posToIndex(p1, idx1);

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
    t_max(i) = step(i) > 0 ? (idx0(i) + 1) - p0(i) / sdfPtr_-> getResolution() : p0(i) / sdfPtr_-> getResolution() - idx0(i);
  }
  t_max = t_max.cwiseProduct(delta_t);

  Eigen::Vector3i rayIdx = idx0;
  while ((rayIdx - idx1).squaredNorm() > 1) 
  { 
    std::cout << "rayIdx is: "<< rayIdx << std::endl;

    if (sdfPtr_ -> isOccupied(rayIdx)) 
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

inline bool decompSFC::checkLineValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1, double max_dist) 
{ 
  if (!sdfPtr_ ->isInMap(p0) || !sdfPtr_ ->isInMap(p1))
  {
      ROS_INFO_THROTTLE(1.0, "CheckLineValid function: Point not in map");
      return false;
  }
  
  if ((p0 - p1).norm() > max_dist)
  {   
      return false;
  }
  
  std::vector<Eigen::Vector3i> castedPointsIndex;
  raycast::RayCaster(sdfPtr_ ->pos2idx(p0), sdfPtr_ ->pos2idx(p1), castedPointsIndex);

  for (auto& pointIndex : castedPointsIndex)
  {   
      Eigen::Vector3d castedPoint = sdfPtr_ -> idx2pos(pointIndex);
      if (sdfPtr_ -> isOccupied(castedPoint))
      {
          return false;
      }
  }
  return true;
}

bool inline decompSFC::checkRayValid(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1) const 
{
  Eigen::Vector3d dp = p1 - p0;
  Eigen::Vector3i idx0, idx1;
  sdfPtr_ -> posToIndex(p0, idx0);
  sdfPtr_ -> posToIndex(p1, idx1);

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
    t_max(i) = step(i) > 0 ? (idx0(i) + 1) - p0(i) / sdfPtr_-> getResolution() : p0(i) / sdfPtr_-> getResolution() - idx0(i);
  }                                                            
  t_max = t_max.cwiseProduct(delta_t);
  Eigen::Vector3i rayIdx = idx0;

  while ((rayIdx - idx1).squaredNorm() > 1) 
  {
    if (sdfPtr_ -> isOccupied(rayIdx)) 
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
}

inline void decompSFC::compressPoly(Polyhedron3D& poly, double dx) 
{
  vec_E<Hyperplane3D> hyper_planes = poly.hyperplanes();
  for (uint j = 0; j < hyper_planes.size(); j++) 
  {
    hyper_planes[j].p_ = hyper_planes[j].p_ - hyper_planes[j].n_ * dx;
  }
  poly = Polyhedron3D(hyper_planes);
}

inline void decompSFC::compressPoly(Eigen::MatrixXd& poly, double dx) 
{
  for (int i = 0; i < poly.cols(); ++i) 
  {
    poly.col(i).tail(3) = poly.col(i).tail(3) - poly.col(i).head(3) * dx;
  }
}


inline void decompSFC::getPointCloudAroundLine(const vec_Vec3f& line,
                                               const int maxWidth,
                                               vec_Vec3f& pc) 
{
  pc.clear();
  Eigen::Vector3d p0 = line.front();
  Eigen::Vector3d p1 = line.back();
  
  Eigen::Vector3i idx0, idx1;
  sdfPtr_ -> posToIndex(p0, idx0);
  sdfPtr_ -> posToIndex(p1, idx1);

  Eigen::Vector3i d_idx = idx1 - idx0;
  Eigen::Vector3i step = d_idx.array().sign().cast<int>();
  Eigen::Vector3d delta_t;
  Eigen::Vector3i tmp_p, margin;

  margin.setConstant(maxWidth);    
  for (tmp_p.x() = idx0.x() - margin.x(); tmp_p.x() <= idx0.x() + margin.x(); ++tmp_p.x()) 
  {
    for (tmp_p.y() = idx0.y() - margin.y(); tmp_p.y() <= idx0.y() + margin.y(); ++tmp_p.y()) 
    {
      for (tmp_p.z() = idx0.z() - margin.z(); tmp_p.z() <= idx0.z() + margin.z(); ++tmp_p.z()) 
      {
        if (sdfPtr_ -> isOccupied1(tmp_p)) 
        { 
          Eigen::Vector3d temp_pos;
          sdfPtr_ -> indexToPos(tmp_p, temp_pos);
          pc.push_back(temp_pos);
        }
      }
    }
  }

  for (int i = 0; i < 3; ++i) 
  {
    delta_t(i) = d_idx(i) == 0 ? 2.0 : 1.0 / std::abs(d_idx(i));  
  }
  Eigen::Vector3d t_max;
  for (int i = 0; i < 3; ++i) 
  {
    t_max(i) = step(i) > 0 ? std::ceil(p0(i)) - p0(i) : p0(i) - std::floor(p0(i));
  }
  t_max = t_max.cwiseProduct(delta_t);
  Eigen::Vector3i rayIdx = idx0;

  
  while (rayIdx != idx1) 
  {
    
    int s_dim = 0;
    for (int i = 1; i < 3; ++i) 
    {
      s_dim = t_max(i) < t_max(s_dim) ? i : s_dim;
    }
    rayIdx(s_dim) += step(s_dim);
    t_max(s_dim) += delta_t(s_dim);
    margin.setConstant(maxWidth);
    margin(s_dim) = 0;
    Eigen::Vector3i center = rayIdx;
    center(s_dim) += maxWidth * step(s_dim);
    for (tmp_p.x() = center.x() - margin.x(); tmp_p.x() <= center.x() + margin.x(); ++tmp_p.x()) {
      for (tmp_p.y() = center.y() - margin.y(); tmp_p.y() <= center.y() + margin.y(); ++tmp_p.y()) {
        for (tmp_p.z() = center.z() - margin.z(); tmp_p.z() <= center.z() + margin.z(); ++tmp_p.z()) {
          if (sdfPtr_ -> isOccupied(tmp_p)) 
          {
            Eigen::Vector3d temp_pos;
            sdfPtr_ -> indexToPos(tmp_p, temp_pos);
            pc.push_back(temp_pos);
          }
        }
      }
    }
  }
}

inline bool decompSFC::filterCorridor(std::vector<Eigen::MatrixXd>& hPolys) 
{
    
    bool ret = false;
    if (hPolys.size() <= 2) 
    {
      return ret;
    }
    std::vector<Eigen::MatrixXd> ret_polys;
    Eigen::MatrixXd hPoly0 = hPolys[0];
    Eigen::MatrixXd curIH;
    Eigen::Vector3d interior;
    for (int i = 2; i < (int)hPolys.size(); i++) 
    {
      curIH.resize(6, hPoly0.cols() + hPolys[i].cols());
      curIH << hPoly0, hPolys[i];
      if (geo_utils::findInteriorDist1(curIH, interior) < 1.0) 
      {
        ret_polys.push_back(hPoly0);
        hPoly0 = hPolys[i - 1];
      } else {
        ret = true;
      }
    }
    ret_polys.push_back(hPoly0);
    ret_polys.push_back(hPolys.back());
    hPolys = ret_polys;
    return ret;
  }

inline void decompSFC::refinePath(std::vector<Eigen::Vector3d>& path, double max_dist) 
{
    std::vector<Eigen::Vector3d> refined_path;

    for (size_t i = 0; i < path.size() - 1; ++i) 
    {
        refined_path.push_back(path[i]);  

        Eigen::Vector3d diff = path[i + 1] - path[i];
        double dist = diff.norm();

        
        if (dist > max_dist) {
            int num_segments = static_cast<int>(std::ceil(dist / max_dist)); 
            Eigen::Vector3d step = diff / num_segments;

            for (int j = 1; j < num_segments; ++j)
            {
                refined_path.push_back(path[i] + j * step);
            }
        }
    }
    
    refined_path.push_back(path.back());
    path = std::move(refined_path);

    for (size_t i = 0; i < path.size() -2; i++)
    {
        double dist = (path[i + 1] - path[i]).norm();
        
    }
    
}


inline bool decompSFC::generateSFC(const std::vector<Eigen::Vector3d>& path,         
                                   const double max_dist,                            
                                   const double bbox_width,                          
                                   std::vector<Eigen::MatrixXd>& hPolys)             
{ 
  if (path.size() <= 1)
  {
    std::cout << "Path size too short, please check" << std::endl;
  }

  int idx = 0;
  int path_len = path.size();     

  vec_Vec3f obs_pc;                                                                   
  int maxWidth = bbox_width / sdfPtr_-> getResolution();                              
  EllipsoidDecomp3D decomp_util;                                                      
  vec_E<Polyhedron3D> decompPolys;
  decomp_util.set_local_bbox(Eigen::Vector3d(bbox_width, bbox_width, bbox_width));    

  while (idx < path_len - 1)      
  {  
    int next_idx = idx;           
    
    while (next_idx + 1 < path_len && checkLineValid(path[idx], path[next_idx + 1], max_dist))  
    { 
      next_idx ++;
    }
    vec_Vec3f line;                                        
    line.push_back(path[idx]);
    line.push_back(path[next_idx]);                        
    
    getPointCloudAroundLine(line, maxWidth, obs_pc);       
    
    decomp_util.set_obs(obs_pc);                           
    decomp_util.dilate(line);                              
    Polyhedron3D poly = decomp_util.get_polyhedrons()[0];  
                                                           
    decompPolys.push_back(poly);
    
    
    idx = next_idx;
    while (idx + 1 < path_len && decompPolys.back().inside(path[idx + 1]))   
    {
        idx++;
    }
  }

  hPolys.clear();                      
  Eigen::MatrixXd current_poly;        
  for (uint i = 0; i < decompPolys.size(); i++) 
  {
    vec_E<Hyperplane3D> current_hyperplanes = decompPolys[i].hyperplanes();
    current_poly.resize(6, current_hyperplanes.size());
    for (uint j = 0; j < current_hyperplanes.size(); j++) 
    {
      current_poly.col(j) << current_hyperplanes[j].n_, current_hyperplanes[j].p_;
    }
    hPolys.push_back(current_poly);
  }

  filterCorridor(hPolys);
  
  Eigen::MatrixXd curIH;
  Eigen::Vector3d interior;
  std::vector<int> inflate(hPolys.size(), 0);
  for (int i = 0; i < (int)hPolys.size(); i++) 
  {
    if (geo_utils::findInteriorDist1(current_poly, interior) < 0.1) 
    {
      inflate[i] = 1;
    } else 
    {
      compressPoly(hPolys[i], 0.1);
    }
  }
  for (int i = 1; i < (int)hPolys.size(); i++) 
  {
    curIH.resize(6, hPolys[i - 1].cols() + hPolys[i].cols());
    curIH << hPolys[i - 1], hPolys[i];
    if (!geo_utils::findInterior1(curIH, interior)) 
    {
      if (!inflate[i - 1]) 
      {
        compressPoly(hPolys[i - 1], -0.1);
        inflate[i - 1] = 1;
      }
    } else 
    {
      continue;
    }
    curIH << hPolys[i - 1], hPolys[i];
    if (!geo_utils::findInterior1(curIH, interior)) 
    {
      if (!inflate[i]) 
      {
        compressPoly(hPolys[i], -0.1);
        inflate[i] = 1;
      }
    }
  }
  visCorridor(hPolys);
  return true;
}

inline void decompSFC::convertPolyhedrons(const std::vector<Eigen::MatrixXd>& hPolys, 
                                          std::vector<Eigen::MatrixX4d>& newhPolys) 
{
    newhPolys.clear();
    newhPolys.reserve(hPolys.size());

    for (const auto& hPoly : hPolys) 
    {
        int num_planes = hPoly.cols();
        Eigen::MatrixX4d convertedPoly(num_planes, 4);

        for (int i = 0; i < num_planes; ++i) 
        {
            Eigen::Vector3d normal = hPoly.col(i).head<3>();  
            Eigen::Vector3d point = hPoly.col(i).tail<3>();   
            double distance = - normal.dot(point);              

            convertedPoly.row(i).head<3>() = normal;
            convertedPoly(i, 3) = distance;
        }
        newhPolys.push_back(convertedPoly);
    }
}

inline void decompSFC::visCorridor(const vec_E<Polyhedron3D>& polyhedra) 
{
  decomp_ros_msgs::PolyhedronArray poly_msg = DecompROS::polyhedron_array_to_ros(polyhedra);
  poly_msg.header.frame_id = "world";
  poly_msg.header.stamp = ros::Time::now();
  hPolyPub_.publish(poly_msg);
}

inline void decompSFC::visCorridor(const std::vector<Eigen::MatrixXd>& hPolys) 
{
  vec_E<Polyhedron3D> decompPolys;
  for (const auto& poly : hPolys) 
  {
    vec_E<Hyperplane3D> hyper_planes;
    hyper_planes.resize(poly.cols());
    for (int i = 0; i < poly.cols(); ++i) 
    {
      hyper_planes[i].n_ = poly.col(i).head(3);
      hyper_planes[i].p_ = poly.col(i).tail(3);
    }
    decompPolys.emplace_back(hyper_planes);
  }
  visCorridor(decompPolys);
}

inline bool decompSFC::rayValid(const Eigen::Vector3i& idx0, const Eigen::Vector3i& idx1) 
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
    if (sdfPtr_ -> isOccupied(rayIdx)) 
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

inline int decompSFC::signum(int x)                                
{
  return x == 0 ? 0 : x < 0 ? -1 : 1;
}

inline double decompSFC::intbound(double s, double ds)             
{                             
  if (ds < 0) 
  {                                
    return intbound(-s, -ds);
  } else 
  {
    s = mod(s, 1);                                                 
    return (1 - s) / ds;
  }
}

inline void decompSFC::rayCast(const Eigen::Vector3d& start, 
                               const Eigen::Vector3d& end, 
                               std::vector<Eigen::Vector3d>& output) 
{
  
  int x = (int)std::floor(start.x());
  int y = (int)std::floor(start.y());
  int z = (int)std::floor(start.z());
  int endX = (int)std::floor(end.x());
  int endY = (int)std::floor(end.y());
  int endZ = (int)std::floor(end.z());

  Eigen::Vector3d direction = (end - start);
  double maxDist = direction.squaredNorm();
  double dx = endX - x;              
  double dy = endY - y;
  double dz = endZ - z;

  int stepX = (int)signum((int)dx);
  int stepY = (int)signum((int)dy);
  int stepZ = (int)signum((int)dz);

  double tMaxX = intbound(start.x(), dx);
  double tMaxY = intbound(start.y(), dy);
  double tMaxZ = intbound(start.z(), dz);
  
  double tDeltaX = ((double)stepX) / dx;
  double tDeltaY = ((double)stepY) / dy;
  double tDeltaZ = ((double)stepZ) / dz;

  output.clear();
  if (stepX == 0 && stepY == 0 && stepZ == 0) return;

  double dist = 0;
  while (true) 
  {
    output.push_back(Eigen::Vector3d(x, y, z));
    dist = (Eigen::Vector3d(x, y, z) - start).squaredNorm();

    if (dist > maxDist) return;
    if (output.size() > 1500) 
    {
      std::cerr << "Error, too many racyast voxels." << std::endl;
      throw std::out_of_range("Too many raycast voxels");
    }

    if (x == endX && y == endY && z == endZ)  break;
    
    if (tMaxX < tMaxY) 
    {
      if (tMaxX < tMaxZ) 
      {
        
        x += stepX;
        
        tMaxX += tDeltaX;
      } else 
      {
        z += stepZ;
        tMaxZ += tDeltaZ;
      }
    } else 
    {
      if (tMaxY < tMaxZ) 
      {
        y += stepY;
        tMaxY += tDeltaY;
      } else 
      {
        z += stepZ;
        tMaxZ += tDeltaZ;
      }
    }
  }
}

}
#endif


