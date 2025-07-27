#ifndef RAYCAST_HPP
#define RAYCAST_HPP

#include <Eigen/Eigen>
#include <cmath>
#include <vector>
#include <iostream>

namespace raycast{

inline int signum(int x) 
{
    return x == 0 ? 0 : x < 0 ? -1 : 1;
}

// Modular arithmetic
inline double mod(double value, double modulus) 
{
    return fmod(fmod(value, modulus) + modulus, modulus);
}

// Integer boundary calculation
inline double intbound(double s, double ds) 
{
    if (ds < 0) return intbound(-s, -ds);
    s = mod(s, 1);
    return (1 - s) / ds;
}

// 给定起始点和终点, 步进的单位为1,不是resolution
inline void RayCaster(const Eigen::Vector3d& start, 
                      const Eigen::Vector3d& end,
                      std::vector<Eigen::Vector3d>& output) 
{
    int x = static_cast<int>(std::floor(start.x()));
    int y = static_cast<int>(std::floor(start.y()));
    int z = static_cast<int>(std::floor(start.z()));
    int endX = static_cast<int>(std::floor(end.x()));
    int endY = static_cast<int>(std::floor(end.y()));
    int endZ = static_cast<int>(std::floor(end.z()));
    Eigen::Vector3d direction = end - start;
    double maxDist = direction.squaredNorm();

    double dx = endX - x, dy = endY - y, dz = endZ - z;
    int stepX = signum(static_cast<int>(dx));
    int stepY = signum(static_cast<int>(dy));
    int stepZ = signum(static_cast<int>(dz));

    double tMaxX = intbound(start.x(), dx);
    double tMaxY = intbound(start.y(), dy);
    double tMaxZ = intbound(start.z(), dz);
    double tDeltaX = std::abs(1.0 / dx);
    double tDeltaY = std::abs(1.0 / dy);
    double tDeltaZ = std::abs(1.0 / dz);

    // Clear the output vector
    output.clear();
    if (stepX == 0 && stepY == 0 && stepZ == 0) return;

    double dist = 0;
    while (true) 
    {
        // Add the current voxel to the output
        output.emplace_back(x, y, z);

        // Calculate the squared distance and check if it exceeds the maximum distance
        dist = (Eigen::Vector3d(x, y, z) - start).squaredNorm();
        if (dist > maxDist) return;

        // Break the loop if the end voxel is reached
        if (x == endX && y == endY && z == endZ) break;

        // Update the voxel traversal along the ray
        if (tMaxX < tMaxY) {
            if (tMaxX < tMaxZ) 
            {
                x += stepX;
                tMaxX += tDeltaX;
            } else {
                z += stepZ;
                tMaxZ += tDeltaZ;
            }
        } else {
            if (tMaxY < tMaxZ) 
            {
                y += stepY;
                tMaxY += tDeltaY;
            } else {
                z += stepZ;
                tMaxZ += tDeltaZ;
            }
        }
    }
}

// Raycasting with vector output using Eigen::Vector3i
inline void RayCaster(const Eigen::Vector3i& start, 
                      const Eigen::Vector3i& end,
                      std::vector<Eigen::Vector3i>& output) 
{
    // Convert Eigen::Vector3i to Eigen::Vector3d
    Eigen::Vector3d start_d = start.cast<double>();
    Eigen::Vector3d end_d = end.cast<double>();

    // Use a temporary vector to store results from the Eigen::Vector3d version
    std::vector<Eigen::Vector3d> temp_output;
    RayCaster(start_d, end_d, temp_output);

    // Convert Eigen::Vector3d results back to Eigen::Vector3i and store in output
    output.clear();
    for (const auto& point : temp_output) 
    {
        output.emplace_back(point.cast<int>());
    }
}

}

#endif 
