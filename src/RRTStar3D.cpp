// src/RRTStar3D.cpp
#include "RRTStar3D.hpp"
#include <algorithm>
#include <limits>
#include <random>
#include <stdexcept>

RRTStar3D::RRTStar3D(const Kinematics6DOF& robot,
                     const Eigen::VectorXd& q_min,
                     const Eigen::VectorXd& q_max,
                     const std::vector<SphereObstacle>& obstacles,
                     double step_size,
                     double search_radius,
                     double safety_margin)
    : robot_(robot),
      q_min_(q_min),
      q_max_(q_max),
      obstacles_(obstacles),
      step_size_(step_size),
      search_radius_(search_radius),
      safety_margin_(safety_margin) {
    if (q_min_.size() != 6 || q_max_.size() != 6) {
        throw std::invalid_argument("q_min and q_max must have size 6");
    }
}

bool RRTStar3D::isConfigMotionCollisionFree(const Eigen::VectorXd& q1, const Eigen::VectorXd& q2) const {
    double dist = (q2 - q1).norm();
    int steps = std::max(8, static_cast<int>(std::ceil(dist / 0.05)));

    for (int i = 0; i <= steps; ++i) {
        double t = static_cast<double>(i) / static_cast<double>(steps);
        Eigen::VectorXd q_interp = q1 + t * (q2 - q1);
        if (robot_.checkWholeBodyCollision(q_interp, obstacles_, safety_margin_)) {
            return false;
        }
    }
    return true;
}

Eigen::VectorXd RRTStar3D::sampleRandomConfig() const {
    static std::mt19937 gen(42);
    Eigen::VectorXd q_rand(6);
    for (int i = 0; i < 6; ++i) {
        std::uniform_real_distribution<double> dist(q_min_(i), q_max_(i));
        q_rand(i) = dist(gen);
    }
    return q_rand;
}

std::vector<Eigen::VectorXd> RRTStar3D::planJointSpace(const Eigen::VectorXd& q_start,
                                                         const Eigen::VectorXd& q_goal,
                                                         int max_iters) {
    if (robot_.checkWholeBodyCollision(q_start, obstacles_, safety_margin_) ||
        robot_.checkWholeBodyCollision(q_goal, obstacles_, safety_margin_)) {
        return {};
    }

    std::vector<RRTJointNode> tree;
    tree.push_back({q_start, -1, 0.0});
    int goal_idx = -1;

    for (int iter = 0; iter < max_iters; ++iter) {
        Eigen::VectorXd q_sample = (iter % 10 == 0) ? q_goal : sampleRandomConfig();

        int nearest_idx = 0;
        double min_dist = std::numeric_limits<double>::max();
        for (size_t i = 0; i < tree.size(); ++i) {
            double d = (tree[i].q - q_sample).norm();
            if (d < min_dist) {
                min_dist = d;
                nearest_idx = static_cast<int>(i);
            }
        }

        if (min_dist < 1e-9) continue;

        Eigen::VectorXd dir = (q_sample - tree[nearest_idx].q) / min_dist;
        Eigen::VectorXd q_new = tree[nearest_idx].q + std::min(step_size_, min_dist) * dir;

        if (!isConfigMotionCollisionFree(tree[nearest_idx].q, q_new)) {
            continue;
        }

        int best_parent = nearest_idx;
        double min_cost = tree[nearest_idx].cost + (q_new - tree[nearest_idx].q).norm();
        std::vector<int> near_indices;

        for (size_t i = 0; i < tree.size(); ++i) {
            double d = (tree[i].q - q_new).norm();
            if (d <= search_radius_) {
                near_indices.push_back(static_cast<int>(i));
                if (isConfigMotionCollisionFree(tree[i].q, q_new) && tree[i].cost + d < min_cost) {
                    best_parent = static_cast<int>(i);
                    min_cost = tree[i].cost + d;
                }
            }
        }

        int new_idx = static_cast<int>(tree.size());
        tree.push_back({q_new, best_parent, min_cost});

        for (int idx : near_indices) {
            double d = (tree[idx].q - q_new).norm();
            if (isConfigMotionCollisionFree(q_new, tree[idx].q) && min_cost + d < tree[idx].cost) {
                tree[idx].parent = new_idx;
                tree[idx].cost = min_cost + d;
            }
        }

        if ((q_new - q_goal).norm() <= step_size_ && isConfigMotionCollisionFree(q_new, q_goal)) {
            double final_cost = min_cost + (q_goal - q_new).norm();
            goal_idx = static_cast<int>(tree.size());
            tree.push_back({q_goal, new_idx, final_cost});
            break;
        }
    }

    std::vector<Eigen::VectorXd> path;
    if (goal_idx != -1) {
        int curr = goal_idx;
        while (curr != -1) {
            path.push_back(tree[curr].q);
            curr = tree[curr].parent;
        }
        std::reverse(path.begin(), path.end());
    }
    return path;
}
