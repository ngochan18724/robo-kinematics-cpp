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
    auto dh = makeDefaultDH();
    Kinematics6DOF robot(dh, makeDefaultRadii());
    Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
    Eigen::Matrix4d T_actual = robot.forwardKinematics(q);

    Eigen::Matrix4d T_expected = Eigen::Matrix4d::Identity();
    for (size_t i = 0; i < dh.size(); ++i) {
        double ct = std::cos(dh[i].theta + q(i));
        double st = std::sin(dh[i].theta + q(i));
        double ca = std::cos(dh[i].alpha);
        double sa = std::sin(dh[i].alpha);

        Eigen::Matrix4d step_T;
        step_T << ct, -st * ca,  st * sa, dh[i].a * ct,
                  st,  ct * ca, -ct * sa, dh[i].a * st,
                   0,       sa,       ca,      dh[i].d,
                   0,        0,        0,      1;
        T_expected *= step_T;
    }

    double pos_err = (T_actual.block<3, 1>(0, 3) - T_expected.block<3, 1>(0, 3)).norm();
    double rot_err = (T_actual.block<3, 3>(0, 0) - T_expected.block<3, 3>(0, 0)).norm();

    assert(pos_err < 1e-12);
    assert(rot_err < 1e-12);
    std::cout << "[PASS] testForwardKinematics\n";
}

void testInverseKinematics() {
    Kinematics6DOF robot(makeDefaultDH(), makeDefaultRadii());
    Eigen::Vector3d target_pos(0.35, 0.25, 0.35);
    Eigen::Matrix3d target_rot = Eigen::Matrix3d::Identity();

    Eigen::VectorXd q_sol(6);
    q_sol << -0.3, -0.7, 1.1, -0.2, 1.3, 0.0;

    bool converged = robot.inverseKinematics(target_pos, target_rot, q_sol, 1000, 1e-4);
    assert(converged);

    Eigen::Matrix4d T_actual = robot.forwardKinematics(q_sol);
    double pos_err = (T_actual.block<3, 1>(0, 3) - target_pos).norm();

    Eigen::Matrix3d R_err = target_rot * T_actual.block<3, 3>(0, 0).transpose();
    Eigen::AngleAxisd aa(R_err);
    double rot_err = std::abs(aa.angle());

    assert(pos_err < 1e-3);
    assert(rot_err < 1e-2);
    std::cout << "[PASS] testInverseKinematics\n";
}

void testWholeBodyCollisionAndRRTStar() {
    Kinematics6DOF robot(makeDefaultDH(), makeDefaultRadii());

    double d_mid = Kinematics6DOF::pointToSegmentDistance(
        Eigen::Vector3d(0.5, 0.2, 0.0),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(1.0, 0.0, 0.0)
    );
    assert(std::abs(d_mid - 0.2) < 1e-6);

    std::vector<SphereObstacle> obstacles = {
        {Eigen::Vector3d(0.35, 0.0, 0.22), 0.09}
    };
    double safety_margin = 0.02;

    Eigen::VectorXd q_zero = Eigen::VectorXd::Zero(6);
    assert(robot.checkWholeBodyCollision(q_zero, obstacles, safety_margin));

    Eigen::VectorXd q_min = Eigen::VectorXd::Constant(6, -M_PI);
    Eigen::VectorXd q_max = Eigen::VectorXd::Constant(6,  M_PI);
    RRTStar3D planner(robot, q_min, q_max, obstacles, 0.20, 0.40, safety_margin);

    Eigen::VectorXd q_start(6);
    q_start << -0.5, -0.8, 1.1, -0.3, 1.4, 0.0;
    Eigen::VectorXd q_goal(6);
    q_goal <<  0.5, -0.8, 1.1, -0.3, 1.4, 0.0;

    auto path = planner.planJointSpace(q_start, q_goal, 8000);
    assert(!path.empty());

    for (const auto& q_wp : path) {
        assert(!robot.checkWholeBodyCollision(q_wp, obstacles, safety_margin));
    }

    std::cout << "[PASS] testWholeBodyCollisionAndRRTStar (waypoints = " << path.size() << ")\n";
}

} // namespace

int main() {
    testForwardKinematics();
    testInverseKinematics();
    testWholeBodyCollisionAndRRTStar();
    std::cout << "ALL TESTS PASSED!\n";
    return 0;
}
