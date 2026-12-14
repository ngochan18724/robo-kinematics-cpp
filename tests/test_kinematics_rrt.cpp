#include <iostream>
#include <cmath>
#include <cassert>
#include <vector>
#include <Eigen/Dense>
#include "Kinematics6DOF.hpp"
#include "RRTStar3D.hpp"

namespace {

std::vector<DHParam> makeDefaultDH() {
    return {
        {0.0,   M_PI / 2.0,  0.15, 0.0},
        {0.35,  0.0,         0.0,  0.0},
        {0.30,  0.0,         0.0,  0.0},
        {0.0,   M_PI / 2.0,  0.10, 0.0},
        {0.0,  -M_PI / 2.0,  0.10, 0.0},
        {0.0,   0.0,         0.08, 0.0}
    };
}

void testForwardKinematics() {
    Kinematics6DOF robot(makeDefaultDH());
    Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
    Eigen::Matrix4d T = robot.forwardKinematics(q);

    // Khi q = 0:
    // Khâu 1 xoắn pi/2 -> trục z1 hướng theo +y, d1 = 0.15
    // Khâu 2 dài 0.35 -> x = 0.35, z = 0.15
    // Khâu 3 dài 0.30 -> x = 0.65, z = 0.15
    // Khâu 4 có d4 = 0.10 theo +y, khâu 5 có d5 = 0.10 theo -z, khâu 6 có d6 = 0.08 theo +y
    Eigen::Vector3d expected_pos(0.65, 0.18, 0.05);
    double pos_err = (T.block<3, 1>(0, 3) - expected_pos).norm();

    assert(pos_err < 1e-6 && "Forward kinematics position mismatch");
    std::cout << "[PASS] testForwardKinematics (pos_err = " << pos_err << ")\n";
}

void testInverseKinematics() {
    Kinematics6DOF robot(makeDefaultDH());
    Eigen::Vector3d target_pos(0.35, 0.25, 0.35);
    Eigen::Matrix3d target_rot = Eigen::Matrix3d::Identity();

    Eigen::VectorXd q_sol(6);
    q_sol << -0.3, -0.7, 1.1, -0.2, 1.3, 0.0;

    bool converged = robot.inverseKinematics(target_pos, target_rot, q_sol, 1000, 1e-4);
    assert(converged && "Inverse kinematics did not converge");

    Eigen::Matrix4d T_actual = robot.forwardKinematics(q_sol);
    double pos_err = (T_actual.block<3, 1>(0, 3) - target_pos).norm();

    Eigen::Matrix3d R_err = target_rot * T_actual.block<3, 3>(0, 0).transpose();
    Eigen::AngleAxisd aa(R_err);
    double rot_err = std::abs(aa.angle());

    assert(pos_err < 1e-3 && "IK position error too large");
    assert(rot_err < 1e-2 && "IK orientation error too large");
    std::cout << "[PASS] testInverseKinematics (pos_err = " << pos_err
              << ", rot_err = " << rot_err << " rad)\n";
}

void testRRTStar3D() {
    std::vector<SphereObstacle> obstacles = {
        {Eigen::Vector3d(0.35, 0.0, 0.35), 0.12}
    };
    double safety_margin = 0.02;

    RRTStar3D planner(
        Eigen::Vector3d(-0.6, -0.6, 0.05),
        Eigen::Vector3d(0.6, 0.6, 0.8),
        obstacles,
        0.04,
        0.15
    );

    Eigen::Vector3d start_pos(0.35, -0.35, 0.35);
    Eigen::Vector3d goal_pos(0.35,  0.35, 0.35);

    auto path = planner.plan(start_pos, goal_pos, 4000);
    assert(!path.empty() && "RRT* failed to find a valid path");
    assert((path.front() - start_pos).norm() < 1e-6 && "Path must start at start_pos");
    assert((path.back() - goal_pos).norm() < 1e-6 && "Path must end at goal_pos");

    // Kiểm tra các điểm lấy mẫu trên từng đoạn không va chạm vật cản
    for (size_t i = 0; i + 1 < path.size(); ++i) {
        for (int s = 0; s <= 15; ++s) {
            double t = static_cast<double>(s) / 15.0;
            Eigen::Vector3d pt = path[i] + t * (path[i + 1] - path[i]);
            for (const auto& obs : obstacles) {
                double dist = (pt - obs.center).norm();
                assert(dist > obs.radius + safety_margin && "Path collided with obstacle");
            }
        }
    }

    std::cout << "[PASS] testRRTStar3D (waypoints = " << path.size() << ")\n";
}

} // namespace

int main() {
    testForwardKinematics();
    testInverseKinematics();
    testRRTStar3D();
    std::cout << "ALL KINEMATICS & RRT* UNIT TESTS PASSED!\n";
    return 0;
}
