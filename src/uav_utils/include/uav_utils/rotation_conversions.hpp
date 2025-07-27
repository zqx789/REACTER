#ifndef ROTATION_CONVERSIONS_HPP
#define ROTATION_CONVERSIONS_HPP

#include <Eigen/Dense>
#include <cmath>

// 欧拉角转旋转矩阵（rpy顺序）
inline Eigen::Matrix3d EulerToRotation(const Eigen::Vector3d& rpy) 
{
    double c, s;

    Eigen::Matrix3d Rz;
    double y = rpy(2);  // ypr -> rpy
    c = cos(y);
    s = sin(y);
    Rz << c,  s, 0,
         -s, c, 0,
          0, 0, 1;

    Eigen::Matrix3d Ry;
    double p = rpy(1);  // ypr -> rpy
    c = cos(p);
    s = sin(p);
    Ry << c, 0, -s,
          0, 1,  0,
          s, 0,  c;

    Eigen::Matrix3d Rx;
    double r = rpy(0);  // ypr -> rpy
    c = cos(r);
    s = sin(r);
    Rx << 1,  0,  0,
          0,  c, -s,
          0,  s,  c;

    return Rz * Ry * Rx;
}

// 旋转矩阵转欧拉角（rpy顺序）
inline Eigen::Vector3d RotationToEuler(const Eigen::Matrix3d& R) {
    Eigen::Vector3d rpy;
    double r = atan2(R(2, 1), R(2, 2));  // roll
    double p = atan2(-R(2, 0), sqrt(R(2, 1) * R(2, 1) + R(2, 2) * R(2, 2)));  // pitch
    double y = atan2(R(1, 0), R(0, 0));  // yaw
    rpy << r, p, y;
    return rpy;
}


// yaw 转旋转矩阵
inline Eigen::Matrix3d YawToRotation(double& yaw) 
{
    Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
    double c = cos(yaw);
    double s = sin(yaw);
    R << c, -s, 0,
         s,  c, 0,
         0,  0, 1;
    return R;
}

// 四元数转旋转矩阵
inline Eigen::Matrix3d QuaterToRotation(const Eigen::Vector4d& q) {
    double n = q.norm();
    Eigen::Vector4d nq = q / n;

    double w = nq(0), x = nq(1), y = nq(2), z = nq(3);
    Eigen::Matrix3d R;
    R << w*w + x*x - y*y - z*z, 2*(w*z + x*y), 2*(x*z - w*y),
         2*(x*y - w*z), w*w - x*x + y*y - z*z, 2*(w*x + y*z),
         2*(w*y + x*z), 2*(y*z - w*x), w*w - x*x - y*y + z*z;
    return R;
}

// 旋转矩阵转四元数
inline Eigen::Vector4d RotationToQuater(const Eigen::Matrix3d& R) {
    Eigen::Vector4d q;
    double tr = R(0, 0) + R(1, 1) + R(2, 2);
    if (tr > 0) {
        double S = sqrt(tr + 1.0) * 2; 
        q(0) = 0.25 * S;
        q(1) = (R(2, 1) - R(1, 2)) / S;
        q(2) = (R(0, 2) - R(2, 0)) / S; 
        q(3) = (R(1, 0) - R(0, 1)) / S; 
    } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
        double S = sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2; 
        q(0) = (R(2, 1) - R(1, 2)) / S;
        q(1) = 0.25 * S;
        q(2) = (R(0, 1) + R(1, 0)) / S; 
        q(3) = (R(0, 2) + R(2, 0)) / S; 
    } else if (R(1, 1) > R(2, 2)) {
        double S = sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2; 
        q(0) = (R(0, 2) - R(2, 0)) / S;
        q(1) = (R(0, 1) + R(1, 0)) / S; 
        q(2) = 0.25 * S;
        q(3) = (R(1, 2) + R(2, 1)) / S; 
    } else {
        double S = sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2; 
        q(0) = (R(1, 0) - R(0, 1)) / S;
        q(1) = (R(0, 2) + R(2, 0)) / S;
        q(2) = (R(1, 2) + R(2, 1)) / S;
        q(3) = 0.25 * S;
    }
    return q;
}

#endif // CONVERTER_HPP
