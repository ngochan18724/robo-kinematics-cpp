// tests/test_kinematics_rrt.cpp
#include <cassert>
#include <cmath>
#include <iostream>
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

std::vector<double> makeDefaultRadii() {
    return {0.035, 0.03, 0.028, 0.025, 0.022, 0.02};
}

void testForwardKinematics() {
    Kinematics6DOF robot(makeDefaultDH(), makeDefaultRadii());
    Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
    Eigen::Matrix4d T = robot.forwardKinematics(q);

    Eigen::Vector3d expected_pos(0.65, 0.18, 0.05);
    double pos_err = (T.block<3, 1>(0, 3) - expected_pos).norm();

    assert(pos_err < 1e-6 && "Forward kinematics position mismatch");
    std::cout << "[PASS] testForwardKinematics (pos_err = " << pos_err << ")\n";
}

void testInverseKinematics() {
    Kinematics6DOF robot(makeDefaultDH(), makeDefaultRadii());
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

void testWholeBodyCollisionAndRRTStar() {
    Kinematics6DOF robot(makeDefaultDH(), makeDefaultRadii());

    // Kiểm tra khoảng cách điểm tới đoạn thẳng
    double d_mid = Kinematics6DOF::pointToSegmentDistance(
        Eigen::Vector3d(0.5, 0.2, 0.0),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(1.0, 0.0, 0.0)
    );
    assert(std::abs(d_mid - 0.2) < 1e-6 && "Midpoint segment distance mismatch");

    // Vật cản đặt gần khu vực hoạt động
    std::vector<SphereObstacle> obstacles = {
        {Eigen::Vector3d(0.35, 0.0, 0.22), 0.09}
    };
    double safety_margin = 0.02;

    // Cấu hình khi q = 0 có cánh tay duỗi thẳng ngang qua vùng vật cản
    Eigen::VectorXd q_zero = Eigen::VectorXd::Zero(6);
    assert(robot.checkWholeBodyCollision(q_zero, obstacles, safety_margin) &&
           "Expected collision detection for stretched arm near obstacle");

    Eigen::VectorXd q_min = Eigen::VectorXd::Constant(6, -M_PI);
    Eigen::VectorXd q_max = Eigen::VectorXd::Constant(6,  M_PI);
    RRTStar3D planner(robot, q_min, q_max, obstacles, 0.15, 0.35, safety_margin);

    Eigen::VectorXd q_start(6);
    q_start << -0.5, -0.8, 1.1, -0.3, 1.4, 0.0;
    Eigen::VectorXd q_goal(6);
    q_goal <<  0.5, -0.8, 1.1, -0.3, 1.4, 0.0;

    auto path = planner.planJointSpace(q_start, q_goal, 5000);
    assert(!path.empty() && "RRT* failed to find a whole-body collision-free path");

    for (const auto& q_wp : path) {
        assert(!robot.checkWholeBodyCollision(q_wp, obstacles, safety_margin) &&
               "Waypoint on planned path collided with obstacle");
    }

    std::cout << "[PASS] testWholeBodyCollisionAndRRTStar (waypoints = " << path.size() << ")\n";
}

} // namespace

int main() {
    testForwardKinematics();
    testInverseKinematics();
    testWholeBodyCollisionAndRRTStar();
    std::cout << "ALL WHOLE-BODY KINEMATICS & RRT* UNIT TESTS PASSED!\n";
    return 0;
}
