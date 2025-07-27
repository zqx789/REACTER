#ifndef TOOL_FUNCTION_HPP
#define TOOL_FUNCTION_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <cassert>

namespace toolFunction 
{
    // 弧度转换为度
    static double radToDeg(double radians) 
    {
        return radians * 180.0 / M_PI;
    }

    // 度转换为弧度
    static double degToRad(double degrees) 
    {
        return degrees * M_PI / 180.0;
    }

    // 计算视场角，输出为角度
    static void computeFOV(double cx, 
                           double cy, 
                           double fx, 
                           double fy, 
                           int cam_width, 
                           int cam_height, 
                           double& h_fov, 
                           double& v_fov) 
    {
        // 计算视场角（弧度）
        h_fov = 2 * std::atan(cam_width / (2.0 * fx));
        v_fov = 2 * std::atan(cam_height / (2.0 * fy));

        // 转换为角度
        h_fov = radToDeg(h_fov);
        v_fov = radToDeg(v_fov);
    }


    // 计算绕x轴的旋转矩阵
    static Eigen::Matrix3d rotx(double t) 
    {
        Eigen::Matrix3d R;
        R << 1, 0, 0,
             0, cos(t), -sin(t),
             0, sin(t), cos(t);
        return R;
    }

    // 计算绕y轴的旋转矩阵
    static Eigen::Matrix3d roty(double t) 
    {
        Eigen::Matrix3d R;
        R << cos(t), 0, sin(t),
             0, 1, 0,
            -sin(t), 0, cos(t);
        return R;
    }

    // 计算绕z轴的旋转矩阵
    static Eigen::Matrix3d rotz(double t) 
    {
        Eigen::Matrix3d R;
        R << cos(t), -sin(t), 0,
             sin(t), cos(t), 0,
             0, 0, 1;
        return R;
    }

    // 从欧拉角（yaw, pitch, roll）转换到旋转矩阵
    static Eigen::Matrix3d yprToRotMat(const Eigen::Vector3d& ypr) 
    {
        return rotz(ypr.x()) * roty(ypr.y()) * rotx(ypr.z());
    }

    // 从旋转矩阵转换到欧拉角（yaw, pitch, roll）
    static Eigen::Vector3d rotMatToypr(const Eigen::Matrix3d& R) 
    {
        Eigen::Vector3d ypr;
        ypr.x() = atan2(R(1, 0), R(0, 0));
        ypr.y() = atan2(-R(2, 0), R(0, 0) * cos(ypr.x()) + R(1, 0) * sin(ypr.x()));
        ypr.z() = atan2(R(0, 2) * sin(ypr.x()) - R(1, 2) * cos(ypr.x()), -R(0, 1) * sin(ypr.x()) + R(1, 1) * cos(ypr.x()));
        return ypr;
    }

    // 从欧拉角（yaw, pitch, roll）转换到四元数
    static Eigen::Quaterniond yprToquaternion(const Eigen::Vector3d& ypr) 
    {
        double cy = cos(ypr.x() / 2), sy = sin(ypr.x() / 2);
        double cp = cos(ypr.y() / 2), sp = sin(ypr.y() / 2);
        double cr = cos(ypr.z() / 2), sr = sin(ypr.z() / 2);

        Eigen::Quaterniond q;
        q.w() = cr * cp * cy + sr * sp * sy;
        q.x() = sr * cp * cy - cr * sp * sy;
        q.y() = cr * sp * cy + sr * cp * sy;
        q.z() = cr * cp * sy - sr * sp * cy;
        return q;
    }

    // 从四元数转换到欧拉角（yaw, pitch, roll）
    static Eigen::Vector3d quaternionToypr(const Eigen::Quaterniond& q_) 
    {
        Eigen::Quaterniond q = q_.normalized();
        Eigen::Vector3d ypr;
        ypr.z() = atan2(2 * (q.w() * q.x() + q.y() * q.z()), 1 - 2 * (q.x() * q.x() + q.y() * q.y()));
        ypr.y() = asin(2 * (q.w() * q.y() - q.z() * q.x()));
        ypr.x() = atan2(2 * (q.w() * q.z() + q.x() * q.y()), 1 - 2 * (q.y() * q.y() + q.z() * q.z()));
        return ypr;
    }

    //从四元数转换为旋转矩阵
    static Eigen::Matrix3d quatToRotMat(const Eigen::Quaterniond& quat) 
    {
        return quat.normalized().toRotationMatrix();
    }

    //从旋转矩阵转换为四元数
    static Eigen::Quaterniond rotMatToQuat(const Eigen::Matrix3d& rotMat) 
    {
        return Eigen::Quaterniond(rotMat);
    }

    // 获取四元数的yaw角度
    static double getYawFromQuaternion(const Eigen::Quaterniond& q) 
    {
        return quaternionToypr(q).x();
    }

    // 将yaw角度转换为四元数
    static Eigen::Quaterniond yawToQuaternion(double yaw) 
    {
        return Eigen::Quaterniond(rotz(yaw));
    }

    // 计算向量的反对称矩阵
    static Eigen::Matrix3d getSkewSymmetric(const Eigen::Vector3d& v) 
    {
        Eigen::Matrix3d M;
        M << 0, -v.z(), v.y(),
             v.z(), 0, -v.x(),
            -v.y(), v.x(), 0;
        return M;
    }

    // 从反对称矩阵恢复向量
    static Eigen::Vector3d fromSkewSymmetric(const Eigen::Matrix3d& M) 
    {
        Eigen::Vector3d v;
        v << M(2, 1), M(0, 2), M(1, 0);
        return v;
    }

    //由body相对于world的位置及四元数,求变换矩阵; 元素顺序为 (w, x, y, z)
    static Eigen::Matrix4d constructTransform(const Eigen::Vector3d& p, const Eigen::Quaterniond& q) 
    {
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity(); // 初始化为单位矩阵

        // 提取旋转矩阵
        Eigen::Matrix3d R = q.normalized().toRotationMatrix();

        // 填入旋转和平移部分
        T.block<3, 3>(0, 0) = R;    // 旋转矩阵
        T.block<3, 1>(0, 3) = p;    // 平移向量
        return T;
    }


}  // namespace uav_utils

#endif // TOOL_FUNCTION_HPP
