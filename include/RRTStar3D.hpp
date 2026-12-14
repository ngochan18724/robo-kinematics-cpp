#pragma once
#include <Eigen/Dense>
#include <vector>

struct SphereObstacle {
    Eigen::Vector3d center;
    double radius;
};

struct RRTNode {
    Eigen::Vector3d pos;
    int parent;
    double cost;
};

class RRTStar3D {
public:
    RRTStar3D(const Eigen::Vector3d& min_bounds, const Eigen::Vector3d& max_bounds, 
              const std::vector<SphereObstacle>& obstacles, double step_size = 0.05, double search_radius = 0.15);

    std::vector<Eigen::Vector3d> plan(const Eigen::Vector3d& start, const Eigen::Vector3d& goal, int max_iters = 3000);

private:
    Eigen::Vector3d min_b_, max_b_;
    std::vector<SphereObstacle> obstacles_;
    double step_size_;
    double search_radius_;

    bool isCollisionFree(const Eigen::Vector3d& p1, const Eigen::Vector3d& p2) const;
    Eigen::Vector3d sampleFree() const;
};
