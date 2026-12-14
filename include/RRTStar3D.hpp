#pragma once
#include <Eigen/Dense>
#include <vector>
#include "Kinematics6DOF.hpp"

struct RRTJointNode {
    Eigen::VectorXd q;
    int parent;
    double cost;
};

class RRTStar3D {
public:
    RRTStar3D(const Kinematics6DOF& robot,
              const Eigen::VectorXd& q_min,
              const Eigen::VectorXd& q_max,
              const std::vector<SphereObstacle>& obstacles,
              double step_size = 0.20,
              double search_radius = 0.40,
              double safety_margin = 0.02);

    std::vector<Eigen::VectorXd> planJointSpace(const Eigen::VectorXd& q_start,
                                                const Eigen::VectorXd& q_goal,
                                                int max_iters = 8000);

private:
    const Kinematics6DOF& robot_;
    Eigen::VectorXd q_min_;
    Eigen::VectorXd q_max_;
    std::vector<SphereObstacle> obstacles_;
    double step_size_;
    double search_radius_;
    double safety_margin_;

    bool isConfigMotionCollisionFree(const Eigen::VectorXd& q1, const Eigen::VectorXd& q2) const;
    Eigen::VectorXd sampleRandomConfig() const;
};
