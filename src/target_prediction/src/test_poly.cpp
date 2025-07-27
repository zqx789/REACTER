#include <iostream>
#include <vector>
#include <Eigen/Dense>
#include <Eigen/QR> 
#include "gcopter/visualization.hpp"

class WeightedPolynomialCurve {
public:
    
    WeightedPolynomialCurve(const std::vector<Eigen::Vector4d>& observations,
                            const std::vector<double>& weights,
                            int order)
        : order_(order) {
        fitCurve(observations, weights);
    }

    Eigen::Vector3d evaluate(double t) const {
        Eigen::VectorXd powers(order_ + 1);
        for (int i = 0; i <= order_; ++i) {
            powers[i] = std::pow(t, i);
        }

        Eigen::Vector3d point;
        point.x() = powers.dot(coeffs_.col(0));
        point.y() = powers.dot(coeffs_.col(1));
        point.z() = powers.dot(coeffs_.col(2));
        return point;
    }

private:
    int order_; 
    Eigen::MatrixXd coeffs_; 

    void fitCurve(const std::vector<Eigen::Vector4d>& observations,
                  const std::vector<double>& weights) {
        int n = observations.size();
        Eigen::MatrixXd A(n, order_ + 1); 
        Eigen::MatrixXd B(n, 3); 
        Eigen::VectorXd W(n);    
        
        for (int i = 0; i < n; ++i) {
            double t = observations[i][3]; 
            for (int j = 0; j <= order_; ++j) {
                A(i, j) = std::pow(t, j); 
            }
            B(i, 0) = observations[i][0] * weights[i]; 
            B(i, 1) = observations[i][1] * weights[i]; 
            B(i, 2) = observations[i][2] * weights[i]; 
            W(i) = weights[i]; 
        }

        Eigen::MatrixXd W_diag = W.asDiagonal();
        Eigen::MatrixXd A_weighted = W_diag * A;
        Eigen::MatrixXd B_weighted = W_diag * B;
        Eigen::HouseholderQR<Eigen::MatrixXd> qr(A_weighted);
        coeffs_ = qr.solve(B_weighted);
    }
};

int main(int argc, char** argv) {
    
    ros::init(argc, argv, "bezier_curve_predictor");
    ros::NodeHandle nh;

    std::shared_ptr<visualization::Visualization> visPtr_;   
    visPtr_ = std::make_shared<visualization::Visualization>(nh);

    std::vector<Eigen::Vector4d> target_past_observation_;
    std::vector<double> observation_weight_;

    Eigen::Vector4d vec1(18.6117, 16.0855, 1.2, 0);
    Eigen::Vector4d vec2(19.2114, 16.0318, 1.2, 0.653007);
    Eigen::Vector4d vec3(20.0371, 15.8666, 1.2, 1.61501);
    Eigen::Vector4d vec4(20.6654, 15.6497, 1.2, 2.39801);
    Eigen::Vector4d vec5(21.3892, 15.2758, 1.2, 3.35505);
    Eigen::Vector4d vec6(21.7848, 15.0051, 1.2, 3.90301);
    Eigen::Vector4d vec7(23.1562, 13.6183, 1.2, 5.943);
    Eigen::Vector4d vec8(23.3994, 13.2869, 1.2, 6.33001);
    Eigen::Vector4d vec9(23.6612, 12.8963, 1.2, 6.75707);
    
    std::vector<Eigen::Vector4d> vectors = {vec1, vec2, vec3, vec4, vec5, vec6, vec7, vec8, vec9};
    for (const auto& vec : vectors) 
    {
        target_past_observation_.push_back(vec);
        observation_weight_.push_back(1.0);
    }
 
    int polynomial_order = 8;
    WeightedPolynomialCurve curve(target_past_observation_, observation_weight_, polynomial_order);

    std::vector<Eigen::Vector3d> target_future_prediction_;
    double delta = target_past_observation_.back()(3) - target_past_observation_.front()(3);
    double time_step = delta / target_past_observation_.size();
    double t;
    for (int i = 0; i <= 20; i++) 
    {
        t = target_past_observation_.back()(3) + i* time_step;
        Eigen::Vector3d predicted_point = curve.evaluate(t);
        target_future_prediction_.push_back(predicted_point);
    }

    
    std::cout << "预测的未来轨迹点：" << std::endl;
    for (const auto& pt : target_future_prediction_) {
        std::cout << pt.transpose() << std::endl;
    }

    ros::Rate loop_rate(1);  
    
    while (ros::ok()) {
        std::vector<Eigen::Vector3d> target_past_obser_;
        visPtr_->vec4dTo3d(target_past_observation_, target_past_obser_);
        visPtr_->visualize_point_vector( target_past_obser_,"past", visualization::white);
  
        visPtr_->visualize_point_vector( target_future_prediction_,"future", visualization::yellow);
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}