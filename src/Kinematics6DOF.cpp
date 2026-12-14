// include/Kinematics6DOF.hpp
#pragma once
#include <Eigen/Dense>
#include <vector>

struct DHParam {
    double a;      // Chiều dài khâu (link length)
    double alpha;  // Góc xoắn khâu (link twist)
    double d;      // Độ lệch khớp (link offset)
    double theta;  // Góc khớp (joint angle)
};

struct SphereObstacle {
    Eigen::Vector3d center;
    double radius;
};

class Kinematics6DOF {
public:
    Kinematics6DOF(const std::vector<DHParam>& dh_params,
                   const std::vector<double>& link_radii = std::vector<double>(6, 0.03));

    // Tính vị trí 3D của 7 điểm khớp (từ gốc j0 tới đầu công tác j6)
    std::vector<Eigen::Vector3d> getJointPositions(const Eigen::VectorXd& q) const;

    // Động học thuận: Trả về ma trận thuần nhất 4x4 của End-Effector
    Eigen::Matrix4d forwardKinematics(const Eigen::VectorXd& q) const;

    // Tính ma trận Jacobian hình học (6x6)
    Eigen::MatrixXd computeJacobian(const Eigen::VectorXd& q) const;

    // Động học nghịch dùng phương pháp Damped Least Squares
    bool inverseKinematics(const Eigen::Vector3d& target_pos,
                           const Eigen::Matrix3d& target_rot,
                           Eigen::VectorXd& q_out,
                           int max_iters = 500,
                           double tol = 1e-4) const;

    // Khoảng cách ngắn nhất từ tâm cầu tới đoạn thẳng AB
    static double pointToSegmentDistance(const Eigen::Vector3d& point,
                                         const Eigen::Vector3d& seg_a,
                                         const Eigen::Vector3d& seg_b);

    // Kiểm tra va chạm toàn thân (tất cả các khâu capsule) với danh sách vật cản hình cầu
    bool checkWholeBodyCollision(const Eigen::VectorXd& q,
                                 const std::vector<SphereObstacle>& obstacles,
                                 double safety_margin = 0.02) const;

private:
    std::vector<DHParam> dh_;
    std::vector<double> link_radii_;
    Eigen::Matrix4d dhTransform(double a, double alpha, double d, double theta) const;
};
