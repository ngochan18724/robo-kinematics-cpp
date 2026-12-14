#pragma once
#include <Eigen/Dense>
#include <vector>

struct DHParam {
    double a;      // Chiều dài khâu (link length)
    double alpha;  // Góc xoắn khâu (link twist)
    double d;      // Độ lệch khớp (link offset)
    double theta;  // Góc khớp (joint angle)
};

class Kinematics6DOF {
public:
    Kinematics6DOF(const std::vector<DHParam>& dh_params);

    // Tính ma trận biến đổi đồng nhất từ gốc tới từng khớp (trả về danh sách vị trí các khớp)
    std::vector<Eigen::Vector3d> getJointPositions(const Eigen::VectorXd& q) const;

    // Động học thuận: Trả về ma trận thuần nhất 4x4 của End-Effector
    Eigen::Matrix4d forwardKinematics(const Eigen::VectorXd& q) const;

    // Tính ma trận Jacobian hình học (6x6)
    Eigen::MatrixXd computeJacobian(const Eigen::VectorXd& q) const;

    // Động học nghịch dùng phương pháp Damped Least Squares (Levenberg-Marquardt)
    bool inverseKinematics(const Eigen::Vector3d& target_pos, 
                           const Eigen::Matrix3d& target_rot, 
                           Eigen::VectorXd& q_out, 
                           int max_iters = 500, 
                           double tol = 1e-4) const;

private:
    std::vector<DHParam> dh_;
    Eigen::Matrix4d dhTransform(double a, double alpha, double d, double theta) const;
};
