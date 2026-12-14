#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include "Kinematics6DOF.hpp"
#include "RRTStar3D.hpp"

int main() {
    // 1. Cấu hình thông số D-H chuẩn mô phỏng cánh tay 6-DOF (tương tự UR5 thu nhỏ)
    std::vector<DHParam> dh = {
        {0.0,   M_PI/2,  0.15, 0.0},
        {0.35,  0.0,     0.0,  0.0},
        {0.30,  0.0,     0.0,  0.0},
        {0.0,   M_PI/2,  0.10, 0.0},
        {0.0,  -M_PI/2,  0.10, 0.0},
        {0.0,   0.0,     0.08, 0.0}
    };
    Kinematics6DOF robot(dh);

    // 2. Thiết lập vật cản và tìm đường RRT* trong không gian 3D
    std::vector<SphereObstacle> obstacles = {
        {Eigen::Vector3d(0.35, 0.0, 0.35), 0.12} // Quả cầu vật cản chắn giữa đường
    };
    RRTStar3D planner(Eigen::Vector3d(-0.6, -0.6, 0.05), Eigen::Vector3d(0.6, 0.6, 0.8), obstacles, 0.04, 0.15);

    Eigen::Vector3d start_pos(0.35, -0.35, 0.35);
    Eigen::Vector3d goal_pos(0.35,  0.35, 0.35);
    std::cout << "Dang tim quy dao bang RRT*...\n";
    auto waypoints = planner.plan(start_pos, goal_pos);

    if (waypoints.empty()) {
        std::cerr << "Khong tim thay duong di!\n";
        return -1;
    }

    // 3. Giải IK cho từng điểm trên quỹ đạo và xuất tọa độ các khớp ra CSV
    std::ofstream file("trajectory.csv");
    file << "step,j0_x,j0_y,j0_z,j1_x,j1_y,j1_z,j2_x,j2_y,j2_z,j3_x,j3_y,j3_z,j4_x,j4_y,j4_z,j5_x,j5_y,j5_z,j6_x,j6_y,j6_z\n";

    Eigen::VectorXd q_curr(6);
    q_curr << -0.5, -0.8, 1.2, -0.4, 1.5, 0.0; // Góc khớp khởi tạo
    Eigen::Matrix3d target_rot = Eigen::Matrix3d::Identity();

    int step = 0;
    for (const auto& wp : waypoints) {
        robot.inverseKinematics(wp, target_rot, q_curr);
        auto joint_positions = robot.getJointPositions(q_curr);

        file << step++;
        for (const auto& pos : joint_positions) {
            file << "," << pos.x() << "," << pos.y() << "," << pos.z();
        }
        file << "\n";
    }
    file.close();
    std::cout << "Hoan thanh! Da xuat " << step << " buoc quy dao ra trajectory.csv\n";
    return 0;
}
