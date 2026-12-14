#include "RRTStar3D.hpp"
#include <random>
#include <limits>
#include <algorithm>

RRTStar3D::RRTStar3D(const Eigen::Vector3d& min_bounds, const Eigen::Vector3d& max_bounds, 
                     const std::vector<SphereObstacle>& obstacles, double step_size, double search_radius)
    : min_b_(min_bounds), max_b_(max_bounds), obstacles_(obstacles), step_size_(step_size), search_radius_(search_radius) {}

bool RRTStar3D::isCollisionFree(const Eigen::Vector3d& p1, const Eigen::Vector3d& p2) const {
    int steps = 15;
    for (int i = 0; i <= steps; ++i) {
        double t = static_cast<double>(i) / steps;
        Eigen::Vector3d pt = p1 + t * (p2 - p1);
        for (const auto& obs : obstacles_) {
            if ((pt - obs.center).norm() <= obs.radius + 0.02) { // Thêm 2cm biên an toàn
                return false;
            }
        }
    }
    return true;
}

Eigen::Vector3d RRTStar3D::sampleFree() const {
    static std::mt19937 gen(42);
    std::uniform_real_distribution<double> dist_x(min_b_.x(), max_b_.x());
    std::uniform_real_distribution<double> dist_y(min_b_.y(), max_b_.y());
    std::uniform_real_distribution<double> dist_z(min_b_.z(), max_b_.z());
    return Eigen::Vector3d(dist_x(gen), dist_y(gen), dist_z(gen));
}

std::vector<Eigen::Vector3d> RRTStar3D::plan(const Eigen::Vector3d& start, const Eigen::Vector3d& goal, int max_iters) {
    std::vector<RRTNode> tree = {{start, -1, 0.0}};
    int goal_idx = -1;

    for (int iter = 0; iter < max_iters; ++iter) {
        Eigen::Vector3d rand_pt = (iter % 10 == 0) ? goal : sampleFree();

        // Tìm node gần nhất
        int nearest_idx = 0;
        double min_dist = std::numeric_limits<double>::max();
        for (size_t i = 0; i < tree.size(); ++i) {
            double d = (tree[i].pos - rand_pt).norm();
            if (d < min_dist) {
                min_dist = d;
                nearest_idx = i;
            }
        }

        // Mở rộng cây theo step_size
        Eigen::Vector3d dir = (rand_pt - tree[nearest_idx].pos).normalized();
        Eigen::Vector3d new_pos = tree[nearest_idx].pos + std::min(step_size_, min_dist) * dir;

        if (!isCollisionFree(tree[nearest_idx].pos, new_pos)) continue;

        // RRT*: Tìm node cha tối ưu nhất trong bán kính search_radius
        int best_parent = nearest_idx;
        double min_cost = tree[nearest_idx].cost + (new_pos - tree[nearest_idx].pos).norm();
        std::vector<int> near_indices;

        for (size_t i = 0; i < tree.size(); ++i) {
            double d = (tree[i].pos - new_pos).norm();
            if (d <= search_radius_) {
                near_indices.push_back(i);
                if (isCollisionFree(tree[i].pos, new_pos) && tree[i].cost + d < min_cost) {
                    best_parent = i;
                    min_cost = tree[i].cost + d;
                }
            }
        }

        int new_idx = tree.size();
        tree.push_back({new_pos, best_parent, min_cost});

        // Rewire (nối lại dây các node lân cận nếu đi qua new_idx ngắn hơn)
        for (int idx : near_indices) {
            double d = (tree[idx].pos - new_pos).norm();
            if (isCollisionFree(new_pos, tree[idx].pos) && min_cost + d < tree[idx].cost) {
                tree[idx].parent = new_idx;
                tree[idx].cost = min_cost + d;
            }
        }

        if ((new_pos - goal).norm() < step_size_ && isCollisionFree(new_pos, goal)) {
            goal_idx = tree.size();
            tree.push_back({goal, new_idx, min_cost + (goal - new_pos).norm()});
            break;
        }
    }

    std::vector<Eigen::Vector3d> path;
    if (goal_idx != -1) {
        int curr = goal_idx;
        while (curr != -1) {
            path.push_back(tree[curr].pos);
            curr = tree[curr].parent;
        }
        std::reverse(path.begin(), path.end());
    }
    return path;
}
