#include "Kinematics6DOF.hpp"
#include <cmath>

Kinematics6DOF::Kinematics6DOF(const std::vector<DHParam>& dh_params) : dh_(dh_params) {}

Eigen::Matrix4d Kinematics6DOF::dhTransform(double a, double alpha, double d, double theta) const {
    Eigen::Matrix4d T;
    double ct = std::cos(theta), st = std::sin(theta);
    double ca = std::cos(alpha), sa = std::sin(alpha);

    T << ct, -st * ca,  st * sa, a * ct,
         st,  ct * ca, -ct * sa, a * st,
          0,       sa,       ca,      d,
          0,        0,        0,      1;
    return T;
}

std::vector<Eigen::Vector3d> Kinematics6DOF::getJointPositions(const Eigen::VectorXd& q) const {
    std::vector<Eigen::Vector3d> positions;
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    positions.push_back(T.block<3, 1>(0, 3)); // Base (0,0,0)

    for (size_t i = 0; i < dh_.size(); ++i) {
        T = T * dhTransform(dh_[i].a, dh_[i].alpha, dh_[i].d, dh_[i].theta + q(i));
        positions.push_back(T.block<3, 1>(0, 3));
    }
    return positions;
}

Eigen::Matrix4d Kinematics6DOF::forwardKinematics(const Eigen::VectorXd& q) const {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    for (size_t i = 0; i < dh_.size(); ++i) {
        T = T * dhTransform(dh_[i].a, dh_[i].alpha, dh_[i].d, dh_[i].theta + q(i));
    }
    return T;
}

Eigen::MatrixXd Kinematics6DOF::computeJacobian(const Eigen::VectorXd& q) const {
    Eigen::MatrixXd J(6, 6);
    std::vector<Eigen::Vector3d> p(7);
    std::vector<Eigen::Vector3d> z(6);

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    p[0] = T.block<3, 1>(0, 3);
    z[0] = T.block<3, 1>(0, 2);

    for (int i = 0; i < 6; ++i) {
        T = T * dhTransform(dh_[i].a, dh_[i].alpha, dh_[i].d, dh_[i].theta + q(i));
        p[i + 1] = T.block<3, 1>(0, 3);
        if (i < 5) z[i + 1] = T.block<3, 1>(0, 2);
    }

    Eigen::Vector3d p_end = p[6];
    for (int i = 0; i < 6; ++i) {
        J.block<3, 1>(0, i) = z[i].cross(p_end - p[i]); // Vận tốc dài
        J.block<3, 1>(3, i) = z[i];                      // Vận tốc góc
    }
    return J;
}

bool Kinematics6DOF::inverseKinematics(const Eigen::Vector3d& target_pos, 
                                       const Eigen::Matrix3d& target_rot, 
                                       Eigen::VectorXd& q_out, 
                                       int max_iters, 
                                       double tol) const {
    double lambda = 0.05; // Hệ số tắt dần (Damping factor) tránh kỳ dị
    for (int iter = 0; iter < max_iters; ++iter) {
        Eigen::Matrix4d T_curr = forwardKinematics(q_out);
        Eigen::Vector3d pos_err = target_pos - T_curr.block<3, 1>(0, 3);

        // Sai số hướng dùng vector trục-góc từ ma trận xoay sai lệch
        Eigen::Matrix3d R_err = target_rot * T_curr.block<3, 3>(0, 0).transpose();
        Eigen::AngleAxisd aa(R_err);
        Eigen::Vector3d rot_err = aa.axis() * aa.angle();

        Eigen::VectorXd err(6);
        err << pos_err, rot_err;

        if (err.norm() < tol) return true;

        Eigen::MatrixXd J = computeJacobian(q_out);
        Eigen::MatrixXd J_T = J.transpose();
        // Công thức Damped Least Squares: dq = J^T * (J * J^T + lambda^2 * I)^-1 * err
        Eigen::VectorXd dq = J_T * (J * J_T + lambda * lambda * Eigen::MatrixXd::Identity(6, 6)).ldlt().solve(err);
        
        q_out += 0.5 * dq; // Cập nhật góc khớp với learning rate 0.5
    }
    return false;
}
