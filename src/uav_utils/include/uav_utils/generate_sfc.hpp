/*
    MIT License

    Copyright (c) 2021 Zhepei Wang (wangzhepei@live.com)

    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.
*/

#ifndef SFC_GEN_HPP
#define SFC_GEN_HPP

#include "geo_utils.hpp"
#include "firi.hpp"

#include <deque>
#include <memory>
#include <Eigen/Eigen>

//   hpolys = [n11  n12  n13  d1]   
//            [n21  n22  n23  d2] 
//            [n31  n32  n33  d3] 
//            [n41  n42  n43  d4] 
//            [n51  n52  n53  d5] 
//  注: 1. 每行代表一个超平面,前三个元素表示超平面法向量,第4个元素表示该超平面到原点的距离
//      2. 如果超平面与原点的距离与法向量同向则d为正,否则为负

namespace generate_sfc
{   
    inline void createPolys(const std::vector<Eigen::Vector3d>& path,       //前端给定路径
                            const std::vector<Eigen::Vector3d>& points_cloud, //障碍物点云
                            const Eigen::Vector3d& lowCorner,               //地图边界:AABB最左下角
                            const Eigen::Vector3d& highCorner,              //地图边界:AABB最右上角
                            const double& min_dist,                         //path上相邻两点最小不低于1m
                            const double& max_dist,                         //path上相邻两点最大不超过7m
                            const double& infla_size,                       //端点左右方向延伸3m
                            std::vector<Eigen::MatrixX4d>& hRepPolys,       //output:输出的多面体
                            const double eps = 1.0e-6)
    {   
        // 检查路径是否为空
        if (path.empty())
        {
            std::cerr << "Path is empty. P." << std::endl;
            return;
        }

        hRepPolys.clear();
        hRepPolys.reserve(path.size() * 2);    // 预估容量，避免频繁扩展

        // 初始化固定的超平面法向量部分
        static const Eigen::Matrix<double, 6, 3> normals = []() 
        {
            Eigen::Matrix<double, 6, 3> mat;
            mat << 1.0,  0.0,  0.0,
                  -1.0,  0.0,  0.0,
                   0.0,  1.0,  0.0,
                   0.0, -1.0,  0.0,
                   0.0,  0.0,  1.0,
                   0.0,  0.0, -1.0;
            return mat;
        }();

        Eigen::Matrix<double, 6, 4> bd = Eigen::Matrix<double, 6, 4>::Zero();
        bd.leftCols<3>() = normals;

        Eigen::MatrixX4d hp, gap;
        Eigen::Vector3d a, b = path[0];
        std::vector<Eigen::Vector3d> valid_pc;          //有效点云数组
        std::vector<Eigen::Vector3d> bs;
        valid_pc.reserve(points_cloud.size());

        for (size_t i = 1; i < path.size();)
        {
            a = b;
            double distance = (path[i] - a).norm();
            if (distance > max_dist)
            {
                b = a + (path[i] - a).normalized() * max_dist;
            }
            else if (distance < min_dist)
            {   
                i++;
                continue;
            }
            else
            {   
                b = path[i];
                i++;
            }

            //本质是以ab为线,前后左右上下膨胀range尺寸, 然后取内部的点云点作为有效点云;
            bd(0, 3) = -std::min(std::max(a(0), b(0)) + infla_size, highCorner(0));
            bd(1, 3) = +std::max(std::min(a(0), b(0)) - infla_size, lowCorner(0));
            bd(2, 3) = -std::min(std::max(a(1), b(1)) + infla_size, highCorner(1));
            bd(3, 3) = +std::max(std::min(a(1), b(1)) - infla_size, lowCorner(1));
            bd(4, 3) = -std::min(std::max(a(2), b(2)) + infla_size, highCorner(2));
            bd(5, 3) = +std::max(std::min(a(2), b(2)) - infla_size, lowCorner(2));

            valid_pc.clear();
            for (const Eigen::Vector3d &p : points_cloud)
            {
                //这行代码的含义是对于p=[x,y,z]这个障碍物点云,判断xyz分别是否位于线段 ab±range范围内,障碍物点云只有位于这个范围,才会对当前ab线段构建sfc有用;
                if ((bd.leftCols<3>() * p + bd.rightCols<1>()).maxCoeff() < 0.0)
                {
                    valid_pc.emplace_back(p);
                }
            }
            
            //将线段ab附近的点云valid_pc,映射成Eigen::Matrix矩阵,矩阵3行/valid_pc.size列
            Eigen::Map<const Eigen::Matrix<double, 3, -1, Eigen::ColMajor>> pc(valid_pc[0].data(), 3, valid_pc.size());

            firi::firi(bd, pc, a, b, hp);

            if (hRepPolys.size() != 0)
            {
                const Eigen::Vector4d ah(a(0), a(1), a(2), 1.0);
                if (3 <= ((hp * ah).array() > -eps).cast<int>().sum() +
                            ((hRepPolys.back() * ah).array() > -eps).cast<int>().sum())
                {
                    firi::firi(bd, pc, a, a, gap, 1);
                    hRepPolys.emplace_back(gap);
                }
            }

            hRepPolys.emplace_back(hp);
        }
    }

 // 函数定义
    inline bool isPointInPolytope(const Eigen::MatrixX4d& hpolys, const Eigen::Vector3d& point) 
    {
        // 将点扩展为齐次坐标 (x, y, z, 1)
        Eigen::Vector4d homoPoint;
        homoPoint << point, 1.0;

        // 遍历所有超平面
        for (int i = 0; i < hpolys.rows(); ++i) {
            // 计算超平面方程值
            double value = hpolys.row(i).dot(homoPoint);
            
            // 根据超平面方向判断
            // 如果多面体内部为 ax + by + cz + d <= 0
            // 则当 value > 0 时，点在外部
            // 可以根据具体情况调整符号
            if (value > 1e-9) { // 使用一个小的阈值避免浮点误差
                return false;
            }
        }

        // 点在所有超平面内部
        return true;
    }

    //将生成的多个凸多面体进行合并,比如157-->2
    //方法:通过对输入的多面体序列hpolys进行递归判断相邻凸多面体是否有重叠,然后删除重叠进行简化;是否有重叠转换为方程组是否有解进行判断;
    //也可以采用其它方法:eg,首先看第一个hPoly和它最远能重叠的是哪个,然后保留这个,依次递归即可;这种方法更简单好理解;
    // 通过对输入的多面体序列hpolys进行递归判断相邻凸多面体是否有重叠,然后删除重叠进行简化;是否有重叠转换为方程组是否有解进行判断;
    inline void shortCut(const std::vector<Eigen::Vector3d>& path,              //输出path路径点位于第i个凸多面体中
                         std::vector<Eigen::MatrixX4d> &hpolys,             
                         std::deque<int>& idices)
    {
        ROS_INFO_THROTTLE(1.0, "Original hPoly size is: %d", hpolys.size());
        std::vector<Eigen::MatrixX4d> htemp = hpolys;
        if (htemp.size() == 1)
        {
            Eigen::MatrixX4d headPoly = htemp.front();
            htemp.insert(htemp.begin(), headPoly);
        }

        //清除hpolys以存储最新值
        hpolys.clear();
        idices.clear();
        
        int M = htemp.size();
        Eigen::MatrixX4d hPoly;
        bool overlap;
        idices.push_front(M - 1);            //idices表示

        //外层大循环i控制多面体hpolys,倒序遍历;eg,M =8 ,从第7个遍历到第0个,
        for (int i = M - 1; i >= 0; i--)     //从最后一个凸多面体开始往前遍历
        {
            for (int j = 0; j < i; j++)      //从第一个凸多面体开始往后遍历
            {
                if (j < i - 1)               //相邻的凸多面体肯定overlap,所以循环 j < i - 1
                {                            //判断两个凸多面体有无overlap
                    overlap = geo_utils::overlap(htemp[i], htemp[j], 0.01);
                }
                else                         //else情况是j=i-1,两个凸多面体必相邻
                {
                    overlap = true;
                }

                if (overlap)
                {
                    idices.push_front(j);    //push_front的好处是可以使插入的最新元素靠前,就不用调整顺序了
                    // i = j + 1;
                    i = j + 1;                //本质上是i=j,但是由于for循环,i还需要马上执行i--,所以此处给增加一个值抵消i--
                    break;
                }
            }
        }

        if(idices.size() == 2)
        {
            for (size_t i = 0; i < idices.size(); i++)
            {   
                bool isInOnePoly = true;
                for (size_t j = 0; j < path.size(); j++)
                {
                    if (!isPointInPolytope(htemp[i], path[j]))
                    {   
                        isInOnePoly = false;
                        break;
                    } 
                }

                if (isInOnePoly)
                {   
                    idices.clear();
                    idices.push_front(i);
                    hpolys.clear();
                    hpolys.push_back(htemp[i]);
                    return;
                }
            }
        }

        for (const auto &ele : idices)
        {
            hpolys.push_back(htemp[ele]);
        }

        ROS_INFO_THROTTLE(1.0, "New hPoly size is: %d", hpolys.size());
    }

    inline bool redundPolyMerge(const std::vector<Eigen::Vector3d>& path,           //原始的前端搜索的路径M+1
                                std::vector<Eigen::MatrixX4d>& hPolys,              //原始的致密凸多面体M
                                std::vector<int>& muPointIndex)                     //Output:起始点 + overlap点 + 终点 相对原始点列的索引
    {   
        std::vector<Eigen::MatrixX4d> hpolys = hPolys;      
        std::cout << "Original hPoly size is" << hpolys.size() << std::endl;

        hPolys.clear();
        int M = hpolys.size();               //M个凸多面体,M + 1个路径点

        // std::vector<int> muPointIndex;    //(包含起点和终点)
        std::vector<int> hPolyIndex;         //(包含起点和终点)
        muPointIndex.push_back(0);
        hPolyIndex.push_back(0);

        bool overFlag = false; 
        bool skipFlag = false;
        ros::Time iteration_start = ros::Time::now();

        ROS_INFO_THROTTLE(1.0, "M is %d", M);
        for (size_t i = 0; i < M; i++)                   //遍历第i个凸多面体,第i个凸多面体必然包含的点包括path[i]-path[i+1]
        {   
            ros::Duration dura = ros::Time::now() - iteration_start;
            if (dura.toSec() > 0.2)
            {
                return false;
            }
               
            if (isPointInPolytope(hpolys[hPolyIndex.back()], path.back()))   //检查path最后一个点是否位于最后一个凸多面体中
            {
                break;
            }

            ROS_INFO_THROTTLE(1.0, "i is %d", i);
            for (size_t j = i + 1; j < M + 1; j++)       //遍历第j个路径点,从i+1路径点开始;第i个多面体中包含的第一个点是base_point
            {   
                ROS_INFO_THROTTLE(1.0, "j is %d", j);
                bool cur_Point = isPointInPolytope(hpolys[i], path[j]); 
                bool next_Point = isPointInPolytope(hpolys[i], path[j + 1]); 
                if (cur_Point && !next_Point)            //进入此循环代表第j个点是母点
                {   
                    muPointIndex.push_back(j);           //母点j
                    if (isPointInPolytope(hpolys[j], path.back()))   //检查path最后一个点是否位于最后一个凸多面体中
                    {
                        hPolyIndex.push_back(j);
                        //从第j个点开始到最后一个点,构建凸多面体,把最后一个多面体替换掉.
                        overFlag = true;
                        break;
                    }

                    for (size_t k = j + 1; k < M; k++)   //点path[j])固定,滑动凸多面体,找到第一个首先不包含path[j])的凸多面体                  
                    {          
                        ROS_INFO_THROTTLE(1.0, "k is %d", k);
                        bool cur_Poly = isPointInPolytope(hpolys[k], path[j]);
                        if (cur_Poly)
                        {
                            if (isPointInPolytope(hpolys[k], path.back()))   //检查path最后一个点是否位于最后一个凸多面体中
                            {
                                hPolyIndex.push_back(k);
                                overFlag = true;
                                break;
                            }
                        }
                        if (!cur_Poly)                   //j首先不在第k个poly中,则第k-1个hPoly需要保留
                        {   
                            hPolyIndex.push_back(k - 1);
                            if (isPointInPolytope(hpolys[k], path.back()))   //检查path最后一个点是否位于最后一个凸多面体中
                            {
                                hPolyIndex.push_back(k);
                                overFlag = true;
                                break;
                            }

                            skipFlag = true;
                            break;
                        }   
                    }
                    if (skipFlag) break;
                    if (overFlag) break;
                } 
            }
            if (overFlag) break;
            i = hPolyIndex.back() - 1;
        }

        for (size_t i = 0; i < hPolyIndex.size(); ++i) 
        {
            std::cout << "hPolyIndex " <<  hPolyIndex[i] << std::endl;
        }

        for (size_t i = 0; i < muPointIndex.size(); ++i) 
        {
            std::cout << "muPointIndex " <<  muPointIndex[i] << std::endl;
        }

        //当前AABB最远包含的path点,即path[i]属于AABB,但是path[i+1]不属于当前AABB
        //最后包含该path点的AABB,及path属于AABB(k)但是不属于AABB(k+1)

        for (const auto &ele : hPolyIndex)
        {
            hPolys.push_back(hpolys[ele]);
        }
        std::cout << "New hPoly size is" << hPolys.size() << std::endl;
        return true;             
    }
}

#endif


