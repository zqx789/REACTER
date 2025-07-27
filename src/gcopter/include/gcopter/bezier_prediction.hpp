#include <iostream>
#include <vector>
#include <Eigen/Dense>
#include <Eigen/LevenbergMarquardt>

namespace bezier_prediction {

class NinthOrderBezierCurve {
public:
    NinthOrderBezierCurve(const std::vector<Eigen::Vector3d>& control_points)
        : control_points_(control_points) {
        if (control_points.size() != 10) {
            throw std::invalid_argument("九次贝塞尔曲线需要10个控制点。");
        }
    }
    
    Eigen::Vector3d evaluate(double t) const {
        Eigen::Vector3d point = Eigen::Vector3d::Zero();
        double u = 1 - t;
        double binomial_coefficients[10] = {1, 9, 36, 84, 126, 126, 84, 36, 9, 1}; 

        for (int i = 0; i < 10; ++i) {
            point += binomial_coefficients[i] * std::pow(u, 9 - i) * std::pow(t, i) * control_points_[i];
        }
        return point;
    }

    void setControlPoints(const std::vector<Eigen::Vector3d>& control_points) {
        control_points_ = control_points;
    }

private:
    std::vector<Eigen::Vector3d> control_points_;
};


class BezierFittingFunctor : public Eigen::DenseFunctor<double> {
public:
    BezierFittingFunctor(const std::vector<Eigen::Vector3d>& data_points)
        : Eigen::DenseFunctor<double>(data_points.size() * 3, 27), data_points_(data_points) {}  
    
    int operator()(const Eigen::VectorXd& x, Eigen::VectorXd& fvec) const {
        
        std::vector<Eigen::Vector3d> control_points(10);
        for (int i = 0; i < 9; ++i) {
            control_points[i] = Eigen::Vector3d(x[3 * i], x[3 * i + 1], x[3 * i + 2]);
        }
        control_points[9] = data_points_.back();  

        NinthOrderBezierCurve curve(control_points);
        for (int i = 0; i < data_points_.size(); ++i) {
            double t = i / static_cast<double>(data_points_.size() - 1);
            Eigen::Vector3d predicted_point = curve.evaluate(t);

            
            if (3 * i + 3 <= fvec.size()) {
                fvec.segment<3>(3*i) = data_points_[i] - predicted_point;
            } else {
                std::cerr << "索引超出范围: 3*i + 3 > " << fvec.size() << std::endl;
                return -1;
            }
        }
        return 0;
    }

    int df(const Eigen::VectorXd& x, Eigen::MatrixXd& fjac) const { 
    
        fjac.setZero();  

        std::vector<Eigen::Vector3d> control_points(10);
        for (int i = 0; i < 9; ++i) {
            control_points[i] = Eigen::Vector3d(x[3 * i], x[3 * i + 1], x[3 * i + 2]);
        }
        control_points[9] = data_points_.back();  

        NinthOrderBezierCurve curve(control_points);
        double binomial_coefficients[10] = {1, 9, 36, 84, 126, 126, 84, 36, 9, 1};
        
        for (int i = 0; i < data_points_.size(); ++i) {
            double t = i / static_cast<double>(data_points_.size() - 1);
            double u = 1 - t;

            for (int j = 0; j < 9; ++j) {  
                double dB_ij = binomial_coefficients[j] * (
                    (j > 0 ? j * std::pow(t, j - 1) * std::pow(u, 9 - j) : 0) - 
                    (9 - j > 0 ? (9 - j) * std::pow(t, j) * std::pow(u, 8 - j) : 0)
                );

                if (3 * i + 2 < fjac.rows() && 3 * j + 2 < fjac.cols()) {
                    
                    fjac(3 * i, 3 * j)     -= dB_ij;
                    fjac(3 * i + 1, 3 * j) -= dB_ij;
                    fjac(3 * i + 2, 3 * j) -= dB_ij;
                } else {
                    std::cerr << "Index out of bounds in Jacobian matrix: (" << 3 * i << ", " << 3 * j << ")" << std::endl;
                    return -1;  
                }
            }
        }

        return 0;
    }

private:
    std::vector<Eigen::Vector3d> data_points_;
};

} 

int main() {
    
    std::vector<Eigen::Vector3d> pos;
    for (double t = 0; t <= 1; t += 0.1) { 
        double x = t;
        double y = std::pow(t, 3);
        pos.emplace_back(x, y, 0.0); 
    }

    Eigen::VectorXd initial_params(27);  
    for (int i = 0; i < 9; ++i) {
        initial_params[3 * i] = pos[i].x();
        initial_params[3 * i + 1] = pos[i].y();
        initial_params[3 * i + 2] = pos[i].z();
    }
    
    bezier_prediction::BezierFittingFunctor functor(pos);
    Eigen::LevenbergMarquardt<bezier_prediction::BezierFittingFunctor> lm(functor);
    Eigen::VectorXd params = initial_params;
    lm.minimize(params);

    std::vector<Eigen::Vector3d> optimized_control_points(10);
    for (int i = 0; i < 9; ++i) {
        optimized_control_points[i] = Eigen::Vector3d(params[3 * i], params[3 * i + 1], params[3 * i + 2]);
    }
    optimized_control_points[9] = pos.back();  
    bezier_prediction::NinthOrderBezierCurve optimized_curve(optimized_control_points);

    std::vector<Eigen::Vector3d> predict_pos;
    double start_t = 1.1;  
    double time_step = 0.1; 
    for (int i = 0; i < 10; ++i) {
        double t = start_t + i * time_step;
        Eigen::Vector3d predicted_point = optimized_curve.evaluate(t);
        predict_pos.push_back(predicted_point);
    }
    
    for (const auto& point : predict_pos) {
        std::cout << "预测位置: (" << point.x() << ", " << point.y() << ", " << point.z() << ")" << std::endl;
    }
    return 0;
}
