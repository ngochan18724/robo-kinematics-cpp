#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <vector>
#include "Kinematics6DOF.hpp"
#include "RRTStar3D.hpp"

int main() {
    std::vector<DHParam> dh = {
        {0.0,   M_PI / 2.0,  0.15, 0.0},
        {0.35,  0.0,         0.0,  0.0},
        {0.30,  0.0,         0.0,  0.0},
        {0.0,   M_PI / 2.0,  0.10, 0.0},
        {0.0,  -M_PI / 2.0,  0.10, 0.0},
        {0.0,   0.0,         0.08, 0.0}
    };
    std::vector<double> link_radii = {0.035, 0.03, 0.028, 0.025, 0.022, 0.02};
    Kinematics6DOF robot(dh, link_radii);

    std::vector<SphereObstacle> obstacles = {
        {Eigen::Vector3d(0.35, 0.0, 0.25), 0.10}
    };

    Eigen::VectorXd q_min = Eigen::VectorXd::Constant(6, -M_PI);
    Eigen::VectorXd q_max = Eigen::VectorXd::Constant(6,  M_PI);
    double safety_margin = 0.02;

    RRTStar3D planner(robot, q_min, q_max, obstacles, 0.25, 0.45, safety_margin);

    Eigen::Vector3d start_pos(0.35, -0.30, 0.35);
    Eigen::Vector3d goal_pos(0.35,  0.30, 0.35);
    Eigen::Matrix3d target_rot = Eigen::Matrix3d::Identity();

    Eigen::VectorXd q_start(6);
    q_start << -0.5, -0.8, 1.1, -0.3, 1.4, 0.0;
    Eigen::VectorXd q_goal(6);
    q_goal <<  0.5, -0.8, 1.1, -0.3, 1.4, 0.0;

    if (!robot.inverseKinematics(start_pos, target_rot, q_start) ||
        !robot.inverseKinematics(goal_pos, target_rot, q_goal)) {
        std::cerr << "Khong giai duoc IK cho diem dau hoac diem cuoi!\n";
        return 1;
    }

    if (robot.checkWholeBodyCollision(q_start, obstacles, safety_margin)) {
        std::cerr << "Cau hinh q_start bi va cham voi vat can!\n";
        return 1;
    }
    if (robot.checkWholeBodyCollision(q_goal, obstacles, safety_margin)) {
        std::cerr << "Cau hinh q_goal bi va cham voi vat can!\n";
        return 1;
    }

    auto q_path = planner.planJointSpace(q_start, q_goal, 15000);
    if (q_path.empty()) {
        std::cerr << "Khong tim thay quy dao an toan sau 15000 vong lap!\n";
        return 1;
    }

    std::string out_path = std::filesystem::exists("build") ? "build/trajectory.csv" : "trajectory.csv";
    std::ofstream file(out_path);
    if (!file.is_open()) {
        std::cerr << "Khong mo duoc file ghi: " << out_path << "\n";
        return 1;
    }

    file << "step,j0_x,j0_y,j0_z,j1_x,j1_y,j1_z,j2_x,j2_y,j2_z,"
         << "j3_x,j3_y,j3_z,j4_x,j4_y,j4_z,j5_x,j5_y,j5_z,j6_x,j6_y,j6_z\n";

    int step = 0;
    for (const auto& q_wp : q_path) {
        auto joint_positions = robot.getJointPositions(q_wp);
        file << step++;
        for (const auto& pos : joint_positions) {
            file << "," << pos.x() << "," << pos.y() << "," << pos.z();
        }
        file << "\n";
    }
    file.close();

    std::cout << "Da xuat " << step << " buoc quy dao ra " << out_path << "\n";
    return 0;
}
