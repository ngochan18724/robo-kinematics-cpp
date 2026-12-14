// src/Kinematics6DOF.cpp
#include "Kinematics6DOF.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

Kinematics6DOF::Kinematics6DOF(const std::vector<DHParam>& dh_params,
                               const std::vector<double>& link_radii)
    : dh_(dh_params), link_radii_(link_radii) {
    if (link_radii_.size() != dh_.size()) {
        throw std::invalid_argument("link_radii size must match dh_params size");
    }
}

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
    positions.reserve(dh_.size() + 1);

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    positions.push_back(T.block<3, 1>(0, 3)); // Base (j0)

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
        J.block<3, 1>(0, i) = z[i].cross(p_end - p[i]);
        J.block<3, 1>(3, i) = z[i];
    }
    return J;
}

bool Kinematics6DOF::inverseKinematics(const Eigen::Vector3d& target_pos,
                                       const Eigen::Matrix3d& target_rot,
                                       Eigen::VectorXd& q_out,
                                       int max_iters,
                                       double tol) const {
    double lambda = 0.05;
    for (int iter = 0; iter < max_iters; ++iter) {
        Eigen::Matrix4d T_curr = forwardKinematics(q_out);
        Eigen::Vector3d pos_err = target_pos - T_curr.block<3, 1>(0, 3);

        Eigen::Matrix3d R_err = target_rot * T_curr.block<3, 3>(0, 0).transpose();
        Eigen::AngleAxisd aa(R_err);
        Eigen::Vector3d rot_err = aa.axis() * aa.angle();

        Eigen::VectorXd err(6);
        err << pos_err, rot_err;

        if (err.norm() < tol) return true;

        Eigen::MatrixXd J = computeJacobian(q_out);
        Eigen::MatrixXd J_T = J.transpose();
        Eigen::VectorXd dq = J_T * (J * J_T + lambda * lambda * Eigen::MatrixXd::Identity(6, 6)).ldlt().solve(err);

        q_out += 0.5 * dq;
    }
    return false;
}

double Kinematics6DOF::pointToSegmentDistance(const Eigen::Vector3d& point,
                                              const Eigen::Vector3d& seg_a,
                                              const Eigen::Vector3d& seg_b) {
    Eigen::Vector3d ab = seg_b - seg_a;
    double len_sq = ab.squaredNorm();
    if (len_sq < 1e-12) {
        return (point - seg_a).norm();
    }
    double t = ((point - seg_a).dot(ab)) / len_sq;
    t = std::clamp(t, 0.0, 1.0);
    Eigen::Vector3d closest = seg_a + t * ab;
    return (point - closest).norm();
}

bool Kinematics6DOF::checkWholeBodyCollision(const Eigen::VectorXd& q,
                                            const std::vector<SphereObstacle>& obstacles,
                                            double safety_margin) const {
    std::vector<Eigen::Vector3d> joints = getJointPositions(q);

    for (size_t i = 0; i + 1 < joints.size() && i < link_radii_.size(); ++i) {
        const Eigen::Vector3d& p_start = joints[i];
        const Eigen::Vector3d& p_end = joints[i + 1];
        double link_r = link_radii_[i];

        for (const auto& obs : obstacles) {
            double dist = pointToSegmentDistance(obs.center, p_start, p_end);
            double min_allowed = obs.radius + link_r + safety_margin;
            if (dist <= min_allowed) {
                return true; // Va chạm tại khâu i
            }
        }
    }
    return false;
}
