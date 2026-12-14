# robo-kinematics-cpp
# 🦾 6-DOF Robot Kinematics & 3D RRT* Path Planning (C++ / Eigen)

Thư viện giải bài toán Động học thuận/nghịch và lập kế hoạch quỹ đạo tránh vật cản trong không gian 3D cho cánh tay robot 6 bậc tự do, được viết thuần bằng **C++17** và **Eigen3**.

![6-DOF Simulation](simulation.gif)

## ✨ Tính năng nổi bật
* **Forward Kinematics:** Mô hình hóa chuỗi động học bằng bảng tham số Denavit-Hartenberg (D-H) chuẩn.
* **Inverse Kinematics:** Bộ giải số học sử dụng ma trận **Geometric Jacobian** kết hợp kỹ thuật **Damped Least Squares (Levenberg-Marquardt)** giúp hội tụ mượt mà và tránh suy biến tại điểm kỳ dị (Singularity).
* **3D Obstacle Avoidance:** Thuật toán **RRT\*** (Rapidly-exploring Random Tree Star) tối ưu hóa chi phí đường đi và tự động nối lại cây (rewiring) để né vật cản trong không gian làm việc.
* **Zero Heavy Dependencies:** Lõi tính toán chỉ sử dụng duy nhất thư viện đại số tuyến tính Eigen3.

## 🚀 Hướng dẫn Build & Chạy mô phỏng

### 1. Biên dịch mã nguồn C++
```bash
sudo apt-get install libeigen3-dev cmake g++
mkdir build && cd build
cmake .. && make
./robo_sim
